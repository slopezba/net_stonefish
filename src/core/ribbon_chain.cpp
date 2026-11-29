#include "stonefish_net/core/ribbon_chain.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace stonefish_net::core
{
namespace
{
constexpr double kEpsilon = 1e-12;

[[noreturn]] void invalid(const std::string& message) { throw std::invalid_argument("ribbon: " + message); }

bool finite(const Eigen::Vector3d& v) { return v.allFinite(); }

// Giro mínimo de a a b; la identidad si ya coinciden o alguno es nulo
Eigen::Quaterniond minimal_rotation(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
  if (a.squaredNorm() < kEpsilon || b.squaredNorm() < kEpsilon) return Eigen::Quaterniond::Identity();
  return Eigen::Quaterniond::FromTwoVectors(a, b);
}

// v sin su componente a lo largo de t, normalizado
Eigen::Vector3d perpendicular(const Eigen::Vector3d& v, const Eigen::Vector3d& t)
{
  const Eigen::Vector3d p = v - v.dot(t) * t;
  return p.squaredNorm() < kEpsilon ? p : p.normalized();
}
}  // namespace

void validate(const RibbonParams& p)
{
  if (p.segments < 2 || p.segments > 64) invalid("segments must be an integer from 2 to 64");
  if (!(p.length > 0) || !(p.width > 0) || !(p.thickness > 0) || p.thickness > p.width || !std::isfinite(p.length) ||
      !std::isfinite(p.width) || !std::isfinite(p.thickness)) {
    invalid("invalid ribbon dimensions");
  }
  if (!(p.young > 0) || !std::isfinite(p.young) || !(p.density > 0) || !std::isfinite(p.density) ||
      !(p.thin_bending_scale > 0) || !std::isfinite(p.thin_bending_scale)) {
    invalid("invalid material parameters");
  }
  if (!(p.fluid_density >= 0) || !(p.added_mass_scale >= 0) || !(p.drag_thin >= 0) || !(p.drag_wide >= 0) ||
      !(p.drag_tangent >= 0) || !std::isfinite(p.fluid_density) || !std::isfinite(p.added_mass_scale) ||
      !std::isfinite(p.drag_thin) || !std::isfinite(p.drag_wide) || !std::isfinite(p.drag_tangent)) {
    invalid("invalid fluid parameters");
  }
  if (!finite(p.gravity) || !finite(p.axis) || !finite(p.thin) || p.axis.norm() < 1e-9 || p.thin.norm() < 1e-9 ||
      std::abs(p.axis.normalized().dot(p.thin.normalized())) > 1e-6) {
    invalid("axis and thin must be perpendicular, non-zero vectors");
  }
  if (p.clamp_particle < 0 || p.clamp_particle > p.segments || p.clamp_neighbors < 0) {
    invalid("clamp particle outside the chain");
  }
  if (p.substeps < 1 || p.iterations < 1) invalid("substeps and iterations must be at least 1");
}

RibbonChain::RibbonChain(const RibbonParams& params) : params_(params)
{
  validate(params_);
  params_.axis.normalize();
  params_.thin.normalize();
  ds_ = params_.length / params_.segments;
  const double area = params_.width * params_.thickness;
  const double added = params_.added_mass_scale * params_.fluid_density * M_PI * params_.width * params_.width / 4;
  mass_ = (params_.density * area + added) * ds_;
  end_mass_ = mass_ / 2;
  weight_per_particle_ = (params_.density - params_.fluid_density) * area * ds_;
  const double thin_inertia = params_.width * std::pow(params_.thickness, 3) / 12;
  const double wide_inertia = params_.thickness * std::pow(params_.width, 3) / 12;
  stretch_compliance_ = ds_ / (params_.young * area);
  // Un giro theta entre tramos desplaza la partícula |q| = ds sin(theta/2) respecto a la media de sus vecinas; la
  // energía (EI/ds) theta² / 2 equivale a la de un muelle de rigidez 4 EI / ds³ sobre q.
  bend_compliance_thin_ = std::pow(ds_, 3) / (4 * params_.young * thin_inertia * params_.thin_bending_scale);
  bend_compliance_wide_ = std::pow(ds_, 3) / (4 * params_.young * wide_inertia);
  const auto count = static_cast<std::size_t>(params_.segments) + 1;
  x_.assign(count, Eigen::Vector3d::Zero());
  v_.assign(count, Eigen::Vector3d::Zero());
  predicted_.assign(count, Eigen::Vector3d::Zero());
  frames_.assign(static_cast<std::size_t>(params_.segments), Frame{});
  stretch_lambda_.assign(count, 0.0);
  bend_thin_lambda_.assign(count, 0.0);
  bend_wide_lambda_.assign(count, 0.0);
  reset(Eigen::Isometry3d::Identity());
}

bool RibbonChain::pinned(int i) const { return std::abs(i - params_.clamp_particle) <= params_.clamp_neighbors; }

double RibbonChain::inverse_mass(int i) const
{
  if (pinned(i)) return 0.0;
  return 1.0 / (i == 0 || i == params_.segments ? end_mass_ : mass_);
}

double RibbonChain::length_share(int i) const { return i == 0 || i == params_.segments ? ds_ / 2 : ds_; }

Eigen::Matrix3d RibbonChain::basis_local() const
{
  Eigen::Matrix3d b;
  b.col(0) = params_.thin;
  b.col(1) = params_.axis.cross(params_.thin);
  b.col(2) = params_.axis;
  return b;
}

void RibbonChain::reset(const Eigen::Isometry3d& clamp)
{
  clamp_ = clamp;
  clamp_rotation_ = clamp.linear();
  for (int i = 0; i <= params_.segments; ++i) {
    const auto k = static_cast<std::size_t>(i);
    x_[k] = clamp.translation() + clamp_rotation_ * params_.axis * ((i - params_.clamp_particle) * ds_);
    v_[k].setZero();
    predicted_[k] = x_[k];
  }
  compute_frames();
}

void RibbonChain::compute_frames()
{
  const int n = params_.segments;
  std::vector<Eigen::Vector3d> tangent(static_cast<std::size_t>(n));
  Eigen::Vector3d previous = clamp_rotation_ * params_.axis;
  for (int j = 0; j < n; ++j) {
    const Eigen::Vector3d d = x_[static_cast<std::size_t>(j + 1)] - x_[static_cast<std::size_t>(j)];
    tangent[static_cast<std::size_t>(j)] = d.norm() > 1e-9 ? Eigen::Vector3d(d.normalized()) : previous;
    previous = tangent[static_cast<std::size_t>(j)];
  }
  // Marco de referencia: el de la pinza girado lo mínimo hasta el tramo contiguo; de ahí se transporta sin torsión.
  const int reference = std::min(params_.clamp_particle, n - 1);
  const auto ref = static_cast<std::size_t>(reference);
  const Eigen::Vector3d clamp_tangent = clamp_rotation_ * params_.axis;
  Eigen::Vector3d thin = minimal_rotation(clamp_tangent, tangent[ref]) * (clamp_rotation_ * params_.thin);
  thin = perpendicular(thin, tangent[ref]);
  frames_[ref] = {tangent[ref], thin, tangent[ref].cross(thin)};
  for (int j = reference + 1; j < n; ++j) {
    const auto a = static_cast<std::size_t>(j - 1), b = static_cast<std::size_t>(j);
    const Eigen::Vector3d t = perpendicular(minimal_rotation(tangent[a], tangent[b]) * frames_[a].thin, tangent[b]);
    frames_[b] = {tangent[b], t, tangent[b].cross(t)};
  }
  for (int j = reference - 1; j >= 0; --j) {
    const auto a = static_cast<std::size_t>(j + 1), b = static_cast<std::size_t>(j);
    const Eigen::Vector3d t = perpendicular(minimal_rotation(tangent[a], tangent[b]) * frames_[a].thin, tangent[b]);
    frames_[b] = {tangent[b], t, tangent[b].cross(t)};
  }
}

RibbonChain::Frame RibbonChain::particle_frame(int i) const
{
  const int n = params_.segments;
  const Frame& a = frames_[static_cast<std::size_t>(std::max(i - 1, 0))];
  const Frame& b = frames_[static_cast<std::size_t>(std::min(i, n - 1))];
  Eigen::Vector3d tangent = a.tangent + b.tangent;
  tangent = tangent.norm() > 1e-9 ? Eigen::Vector3d(tangent.normalized()) : a.tangent;
  Eigen::Vector3d thin = perpendicular(a.thin + b.thin, tangent);
  if (thin.squaredNorm() < kEpsilon) thin = a.thin;
  return {tangent, thin, tangent.cross(thin)};
}

void RibbonChain::step(double dt, const Eigen::Isometry3d& clamp)
{
  if (!(dt > 0) || !std::isfinite(dt)) invalid("time step must be positive");
  const int n = params_.segments;
  const double h = dt / params_.substeps;
  const Eigen::Quaterniond from(clamp_.linear()), to(clamp.linear());
  const double added_drag = 0.5 * params_.fluid_density;
  for (int s = 1; s <= params_.substeps; ++s) {
    const double u = static_cast<double>(s) / params_.substeps;
    const Eigen::Vector3d origin = (1 - u) * clamp_.translation() + u * clamp.translation();
    clamp_rotation_ = from.slerp(u, to).toRotationMatrix();
    compute_frames();

    // Partículas sujetas: siguen a la pinza; el resto, peso aparente y arrastre (implícito) y predicción
    for (int i = 0; i <= n; ++i) {
      const auto k = static_cast<std::size_t>(i);
      if (pinned(i)) {
        const Eigen::Vector3d target =
          origin + clamp_rotation_ * params_.axis * ((i - params_.clamp_particle) * ds_);
        v_[k] = (target - x_[k]) / h;
        x_[k] = predicted_[k] = target;
        continue;
      }
      const double w = inverse_mass(i);
      v_[k] += h * w * weight_per_particle_ * (i == 0 || i == n ? 0.5 : 1.0) * params_.gravity;
      const Frame f = particle_frame(i);
      const double share = length_share(i);
      const double rate_thin = w * added_drag * params_.drag_thin * params_.width * share;
      const double rate_wide = w * added_drag * params_.drag_wide * params_.thickness * share;
      const double rate_tangent = w * added_drag * params_.drag_tangent * 2 * (params_.width + params_.thickness) * share;
      const double vt = v_[k].dot(f.tangent), v1 = v_[k].dot(f.thin), v2 = v_[k].dot(f.wide);
      const double nt = vt / (1 + h * rate_tangent * std::abs(vt));
      const double n1 = v1 / (1 + h * rate_thin * std::abs(v1));
      const double n2 = v2 / (1 + h * rate_wide * std::abs(v2));
      v_[k] = nt * f.tangent + n1 * f.thin + n2 * f.wide;
      predicted_[k] = x_[k] + h * v_[k];
    }

    std::fill(stretch_lambda_.begin(), stretch_lambda_.end(), 0.0);
    std::fill(bend_thin_lambda_.begin(), bend_thin_lambda_.end(), 0.0);
    std::fill(bend_wide_lambda_.begin(), bend_wide_lambda_.end(), 0.0);
    const double stretch_alpha = stretch_compliance_ / (h * h);
    const double thin_alpha = bend_compliance_thin_ / (h * h);
    const double wide_alpha = bend_compliance_wide_ / (h * h);
    for (int it = 0; it < params_.iterations; ++it) {
      for (int j = 0; j < n; ++j) {
        const auto a = static_cast<std::size_t>(j), b = a + 1;
        const double wa = inverse_mass(j), wb = inverse_mass(j + 1);
        if (wa + wb <= 0) continue;
        const Eigen::Vector3d d = predicted_[b] - predicted_[a];
        const double length = d.norm();
        if (length < kEpsilon) continue;
        const Eigen::Vector3d dir = d / length;
        const double dl = (-(length - ds_) - stretch_alpha * stretch_lambda_[a]) / (wa + wb + stretch_alpha);
        stretch_lambda_[a] += dl;
        predicted_[a] -= wa * dl * dir;
        predicted_[b] += wb * dl * dir;
      }
      for (int i = 1; i < n; ++i) {
        const auto m = static_cast<std::size_t>(i), a = m - 1, b = m + 1;
        const double wm = inverse_mass(i), wa = inverse_mass(i - 1), wb = inverse_mass(i + 1);
        if (wm + wa + wb <= 0) continue;
        const Frame f = particle_frame(i);
        const double sum = wm + (wa + wb) / 4;
        // C = d·q con q = p_i - (p_{i-1} + p_{i+1}) / 2: gradiente d en p_i y -d/2 en cada vecina
        auto solve = [&](const Eigen::Vector3d& axis, double alpha, std::vector<double>& lambda) {
          const double c = axis.dot(predicted_[m] - (predicted_[a] + predicted_[b]) / 2);
          const double dl = (-c - alpha * lambda[m]) / (sum + alpha);
          lambda[m] += dl;
          predicted_[m] += wm * dl * axis;
          predicted_[a] -= wa * dl * axis / 2;
          predicted_[b] -= wb * dl * axis / 2;
        };
        solve(f.thin, thin_alpha, bend_thin_lambda_);
        solve(f.wide, wide_alpha, bend_wide_lambda_);
      }
    }
    for (int i = 0; i <= n; ++i) {
      const auto k = static_cast<std::size_t>(i);
      if (pinned(i)) continue;
      v_[k] = (predicted_[k] - x_[k]) / h;
      x_[k] = predicted_[k];
    }
  }
  clamp_ = clamp;
  clamp_rotation_ = clamp.linear();
  compute_frames();
}

Eigen::Isometry3d RibbonChain::pose_from(const Eigen::Vector3d& position, const Frame& frame) const
{
  Eigen::Matrix3d world;
  world.col(0) = frame.thin;
  world.col(1) = frame.wide;
  world.col(2) = frame.tangent;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = world * basis_local().transpose();
  pose.translation() = position;
  return pose;
}

Eigen::Isometry3d RibbonChain::particle_pose(int index) const
{
  const int i = std::clamp(index, 0, params_.segments);
  return pose_from(x_[static_cast<std::size_t>(i)], particle_frame(i));
}

Eigen::Isometry3d RibbonChain::segment_pose(int index) const
{
  const int j = std::clamp(index, 0, params_.segments - 1);
  const auto k = static_cast<std::size_t>(j);
  return pose_from((x_[k] + x_[k + 1]) / 2, frames_[k]);
}

}  // namespace stonefish_net::core
