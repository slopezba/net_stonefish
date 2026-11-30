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

RibbonChain::RibbonChain(const RibbonParams& params)
  : RibbonChain(params, {{params.clamp_particle, params.clamp_neighbors}})
{
}

RibbonChain::RibbonChain(const RibbonParams& params, const std::vector<RibbonClamp>& clamps)
  : params_(params), clamps_(clamps)
{
  if (clamps_.empty()) invalid("at least one clamp is required");
  params_.clamp_particle = clamps_.front().particle;
  params_.clamp_neighbors = clamps_.front().neighbors;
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
  pin_owner_.assign(count, -1);
  segment_span_.assign(params_.segments, -1);
  substep_mass_.resize(count);
  int previous = -2;
  for (std::size_t k = 0; k < clamps_.size(); ++k) {
    const auto [particle, neighbors] = clamps_[k];
    if (particle < 0 || particle > params_.segments || neighbors < 0) invalid("clamp particle outside the chain");
    const int first = particle - std::min(neighbors, particle);
    const int last = particle + std::min(neighbors, params_.segments - particle);
    if (first - previous < 2) invalid("clamps must be ordered and separated by a free particle");
    if (k > 0) {
      std::fill(segment_span_.begin() + previous, segment_span_.begin() + first, static_cast<int>(spans_.size()));
      spans_.push_back({previous, first});
    }
    std::fill(pin_owner_.begin() + first, pin_owner_.begin() + last + 1, static_cast<int>(k));
    previous = last;
  }
  clamp_poses_.assign(clamps_.size(), Eigen::Isometry3d::Identity());
  substep_poses_ = clamp_poses_;
  x_.assign(count, Eigen::Vector3d::Zero());
  v_.assign(count, Eigen::Vector3d::Zero());
  predicted_.assign(count, Eigen::Vector3d::Zero());
  frames_.assign(static_cast<std::size_t>(params_.segments), Frame{});
  stretch_lambda_.assign(count, 0.0);
  bend_thin_lambda_.assign(count, 0.0);
  bend_wide_lambda_.assign(count, 0.0);
  auto initial = clamp_poses_;
  for (std::size_t k = 1; k < clamps_.size(); ++k) {
    initial[k].translation() = params_.axis * ((clamps_[k].particle - clamps_.front().particle) * ds_);
  }
  reset(initial);
}

bool RibbonChain::pinned(int i) const { return pin_owner_[i] >= 0; }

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

std::array<int, 2> RibbonChain::span_particles(std::size_t span) const
{
  const auto& s = spans_.at(span);
  return {s.first, s.last};
}

double RibbonChain::span_arc_length(std::size_t span) const
{
  const auto [first, last] = span_particles(span);
  return (last - first) * ds_;
}

double RibbonChain::span_chord(std::size_t span) const
{
  const auto [first, last] = span_particles(span);
  return (x_[last] - x_[first]).norm();
}

Eigen::Vector3d RibbonChain::target(int i, const Eigen::Isometry3d& pose, std::size_t clamp) const
{
  return pose.translation() + pose.linear() * params_.axis * ((i - clamps_[clamp].particle) * ds_);
}

void RibbonChain::reset(const Eigen::Isometry3d& clamp)
{
  if (clamps_.size() != 1) invalid("expected one pose per clamp");
  reset(&clamp);
}

void RibbonChain::reset(const std::vector<Eigen::Isometry3d>& clamps)
{
  if (clamps.size() != clamps_.size()) invalid("expected one pose per clamp");
  reset(clamps.data());
}

void RibbonChain::reset(const Eigen::Isometry3d* clamps)
{
  std::copy_n(clamps, clamps_.size(), clamp_poses_.begin());
  clamp_rotation_ = clamps[0].linear();
  std::size_t owner = 0;
  for (int i = 0; i <= params_.segments; ++i) {
    const auto k = static_cast<std::size_t>(i);
    if (pinned(i)) owner = static_cast<std::size_t>(pin_owner_[i]);
    x_[k] = target(i, clamps[owner], owner);
    v_[k].setZero();
  }
  for (auto& span : spans_) {
    span.taut = (x_[span.last] - x_[span.first]).norm() >= (span.last - span.first) * ds_;
    lay_span(x_, span);
  }
  predicted_ = x_;
  compute_frames();
}

void RibbonChain::lay_span(std::vector<Eigen::Vector3d>& positions, const Span& span) const
{
  const int count = span.last - span.first;
  const Eigen::Vector3d start = positions[span.first], chord = positions[span.last] - start;
  if (span.taut) {
    for (int i = 1; i < count; ++i) positions[span.first + i] = start + chord * (static_cast<double>(i) / count);
    return;
  }
  const double distance = chord.norm();
  Eigen::Vector3d along = clamp_rotation_ * params_.axis;
  if (distance > kEpsilon) along = chord / distance;
  Eigen::Vector3d down = perpendicular(params_.gravity, along);
  if (down.squaredNorm() < kEpsilon) down = along.unitOrthogonal();
  // El ángulo de cada lado del polígono se ajusta para que todos los lados midan ds y la cuerda cierre.
  double low = 0, high = M_PI / count;
  for (int search = 0; search < 48; ++search) {
    const double half_angle = (low + high) / 2;
    if (ds_ * std::sin(count * half_angle) > distance * std::sin(half_angle)) low = half_angle;
    else high = half_angle;
  }
  const double angle = high;
  for (int i = 1; i < count; ++i) {
    const double reach = ds_ * std::sin(i * angle) / std::sin(angle);
    const double direction = (count - i) * angle;
    positions[span.first + i] = start + reach * (std::cos(direction) * along + std::sin(direction) * down);
  }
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
  if (clamps_.size() != 1) invalid("expected one pose per clamp");
  step(dt, &clamp);
}

void RibbonChain::step(double dt, const std::vector<Eigen::Isometry3d>& clamps)
{
  if (clamps.size() != clamps_.size()) invalid("expected one pose per clamp");
  step(dt, clamps.data());
}

void RibbonChain::step(double dt, const Eigen::Isometry3d* clamps)
{
  if (!(dt > 0) || !std::isfinite(dt)) invalid("time step must be positive");
  const int n = params_.segments;
  const double h = dt / params_.substeps;
  const bool multiple = !spans_.empty();
  const double added_drag = 0.5 * params_.fluid_density;
  for (int s = 1; s <= params_.substeps; ++s) {
    const double u = static_cast<double>(s) / params_.substeps;
    for (std::size_t k = 0; k < clamps_.size(); ++k) {
      const auto& previous = clamp_poses_[k];
      const Eigen::Quaterniond from(previous.linear()), to(clamps[k].linear());
      substep_poses_[k].translation() = (1 - u) * previous.translation() + u * clamps[k].translation();
      substep_poses_[k].linear() = from.slerp(u, to).toRotationMatrix();
    }
    clamp_rotation_ = substep_poses_.front().linear();
    compute_frames();

    // Partículas sujetas: siguen a la pinza; el resto, peso aparente y arrastre (implícito) y predicción
    for (int i = 0; i <= n; ++i) {
      const auto k = static_cast<std::size_t>(i);
      if (pinned(i)) {
        const auto owner = static_cast<std::size_t>(pin_owner_[i]);
        const Eigen::Vector3d position = target(i, substep_poses_[owner], owner);
        v_[k] = (position - x_[k]) / h;
        x_[k] = predicted_[k] = position;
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

    if (multiple) {
      for (int i = 0; i <= n; ++i) substep_mass_[i] = inverse_mass(i);
      for (auto& span : spans_) {
        const bool was_taut = span.taut;
        span.taut = (predicted_[span.last] - predicted_[span.first]).norm() >= (span.last - span.first) * ds_;
        if (span.taut || was_taut) {
          lay_span(predicted_, span);
          if (span.taut) std::fill(substep_mass_.begin() + span.first + 1, substep_mass_.begin() + span.last, 0.0);
          // Al recuperar holgura, la flecha inicial rompe la singularidad del tramo recto.
          else {
            for (int i = span.first + 1; i < span.last; ++i) x_[i] = predicted_[i];
          }
        }
      }
    }
    auto mass = [&](int i) { return multiple ? substep_mass_[i] : inverse_mass(i); };
    std::fill(stretch_lambda_.begin(), stretch_lambda_.end(), 0.0);
    std::fill(bend_thin_lambda_.begin(), bend_thin_lambda_.end(), 0.0);
    std::fill(bend_wide_lambda_.begin(), bend_wide_lambda_.end(), 0.0);
    const double stretch_alpha = multiple ? 0.0 : stretch_compliance_ / (h * h);
    const double thin_alpha = bend_compliance_thin_ / (h * h);
    const double wide_alpha = bend_compliance_wide_ / (h * h);
    for (int it = 0; it < params_.iterations; ++it) {
      for (int j = 0; j < n; ++j) {
        const auto a = static_cast<std::size_t>(j), b = a + 1;
        const double wa = mass(j), wb = mass(j + 1);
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
        const double wm = mass(i), wa = mass(i - 1), wb = mass(i + 1);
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
    if (multiple) constrain_lengths();
    for (int i = 0; i <= n; ++i) {
      const auto k = static_cast<std::size_t>(i);
      if (pinned(i)) continue;
      v_[k] = (predicted_[k] - x_[k]) / h;
      x_[k] = predicted_[k];
    }
  }
  std::copy_n(clamps, clamps_.size(), clamp_poses_.begin());
  clamp_rotation_ = clamps[0].linear();
  compute_frames();
}

void RibbonChain::constrain_lengths()
{
  const int n = params_.segments;
  std::array<Eigen::Vector3d, 64> directions;
  std::array<double, 64> upper{}, correction{};
  // Proyección conjunta de distancias después de la flexión. Las restricciones solo
  // comparten partículas con sus vecinas, así que J M^-1 J^T es tridiagonal.
  for (int pass = 0; pass < 12; ++pass) {
    double error = 0.0;
    double previous_pivot = 1.0;
    for (int j = 0; j < n; ++j) {
      const double wa = substep_mass_[j], wb = substep_mass_[j + 1];
      const Eigen::Vector3d delta = predicted_[j + 1] - predicted_[j];
      const double length = delta.norm();
      directions[j] = length > kEpsilon ? Eigen::Vector3d(delta / length) : frames_[j].tangent;
      const double residual = wa + wb > 0 ? ds_ - length : 0.0;
      error = std::max(error, std::abs(residual));
      const double lower = j > 0 ? -wa * directions[j - 1].dot(directions[j]) : 0.0;
      const double diagonal = wa + wb > 0 ? wa + wb : 1.0;
      double pivot = diagonal;
      double rhs = residual;
      if (j > 0) {
        upper[j - 1] = lower / previous_pivot;
        pivot -= lower * upper[j - 1];
        rhs -= lower * correction[j - 1];
      }
      // El vano casi recto pierde rango. Regulariza el pivote para acotar la corrección.
      pivot = std::max(pivot, diagonal * 1e-8);
      correction[j] = rhs / pivot;
      previous_pivot = pivot;
    }
    if (error <= 1e-6 * ds_) return;
    for (int j = n - 2; j >= 0; --j) correction[j] -= upper[j] * correction[j + 1];
    for (int i = 0; i <= n; ++i) {
      Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
      if (i > 0) gradient += correction[i - 1] * directions[i - 1];
      if (i < n) gradient -= correction[i] * directions[i];
      const Eigen::Vector3d delta = substep_mass_[i] * gradient;
      const double length = delta.norm();
      predicted_[i] += delta * (length > ds_ ? ds_ / length : 1.0);
    }
  }
  // Si una pose casi recta sigue mal condicionada, vuelve a un arco de longitud exacta.
  for (const auto& span : spans_) {
    if (span.taut) continue;
    for (int j = span.first; j < span.last; ++j) {
      if (std::abs((predicted_[j + 1] - predicted_[j]).norm() - ds_) <= 1e-3 * ds_) continue;
      lay_span(predicted_, span);
      for (int i = span.first + 1; i < span.last; ++i) x_[i] = predicted_[i];
      break;
    }
  }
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
  if (!spans_.empty() && i == clamps_.front().particle) {
    return clamp_poses_.front();
  }
  return pose_from(x_[static_cast<std::size_t>(i)], particle_frame(i));
}

std::array<Eigen::Vector3d, 2> RibbonChain::segment_endpoints(int index) const
{
  const int j = std::clamp(index, 0, params_.segments - 1);
  const int owner = segment_span_[j];
  if (owner < 0 || !spans_[owner].taut) return {x_[j], x_[j + 1]};
  const auto& span = spans_[owner];
  const Eigen::Vector3d chord = x_[span.last] - x_[span.first];
  const Eigen::Vector3d delta = chord.normalized() * ds_;
  const Eigen::Vector3d start = (x_[span.first] + x_[span.last]) / 2 +
                               (j - (span.first + span.last) / 2.0) * delta;
  return {start, start + delta};
}

Eigen::Isometry3d RibbonChain::segment_pose(int index) const
{
  const int j = std::clamp(index, 0, params_.segments - 1);
  const auto k = static_cast<std::size_t>(j);
  const auto [first, last] = segment_endpoints(j);
  return pose_from((first + last) / 2, frames_[k]);
}

}  // namespace stonefish_net::core
