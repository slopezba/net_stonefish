// La brida como cadena XPBD (core::RibbonChain): longitud, reposo, caída por el peso aparente, seguimiento de la
// pinza y rigidez distinta en el eje delgado y en el ancho. Sin ROS ni Stonefish.
#include <gtest/gtest.h>

#include <cmath>

#include "stonefish_net/core/ribbon_chain.hpp"

namespace stonefish_net::test
{

namespace core = stonefish_net::core;
using Eigen::Isometry3d;
using Eigen::Vector3d;

namespace
{
constexpr double kDt = 0.005;

core::RibbonParams params(int segments)
{
  core::RibbonParams p;
  p.segments = segments;
  p.clamp_particle = segments * 2 / 3;
  return p;
}

double max_length_error(const core::RibbonChain& chain)
{
  double worst = 0;
  const auto& x = chain.positions();
  for (std::size_t i = 0; i + 1 < x.size(); ++i) {
    worst = std::max(worst, std::abs((x[i + 1] - x[i]).norm() - chain.segment_length()));
  }
  return worst;
}

Isometry3d pose(const Vector3d& position)
{
  Isometry3d t = Isometry3d::Identity();
  t.translation() = position;
  return t;
}
}  // namespace

// Sin deformar, la punta está a lo largo del eje y su orientación es la de la pinza
TEST(RibbonChain, StraightAtStart)
{
  core::RibbonChain chain(params(6));
  chain.reset(pose(Vector3d(1, 2, 3)));
  const auto p = chain.params();
  const Vector3d expected = Vector3d(1, 2, 3) + p.axis * ((p.segments - p.clamp_particle) * chain.segment_length());
  EXPECT_LE((chain.tip_pose().translation() - expected).norm(), 1e-12);
  EXPECT_LE((chain.tip_pose().linear() - Eigen::Matrix3d::Identity()).norm(), 1e-12);
}

// Con la pinza quieta y sin gravedad la cadena no se mueve
TEST(RibbonChain, RestsWithoutGravity)
{
  auto p = params(6);
  p.gravity.setZero();
  core::RibbonChain chain(p);
  chain.reset(Isometry3d::Identity());
  const Isometry3d tip = chain.tip_pose();
  for (int i = 0; i < 400; ++i) chain.step(kDt, Isometry3d::Identity());
  EXPECT_LE((chain.tip_pose().translation() - tip.translation()).norm(), 1e-9);
}

// Con peso aparente la punta baja (z positiva, hacia abajo) y las partículas siguen separadas la longitud del tramo
TEST(RibbonChain, SagsUnderApparentWeightWithoutStretching)
{
  auto p = params(24);
  p.axis = Vector3d(1, 0, 0);  // tira horizontal
  p.thin = Vector3d(0, 0, 1);  // el eje delgado es el vertical: la cara ancha mira abajo
  p.clamp_particle = 0;
  p.thin_bending_scale = 1;
  core::RibbonChain chain(p);
  chain.reset(Isometry3d::Identity());
  for (int i = 0; i < 4000; ++i) chain.step(kDt, Isometry3d::Identity());
  EXPECT_GT(chain.tip_pose().translation().z(), 1e-4);
  EXPECT_LE(max_length_error(chain), 1e-3 * chain.segment_length());
  for (const auto& x : chain.positions()) EXPECT_TRUE(x.allFinite());
}

// La flexión por el eje delgado es mucho más blanda que por el ancho: misma carga, mayor flecha
TEST(RibbonChain, ThinAxisBendsMoreThanWideAxis)
{
  auto sag = [](const Vector3d& thin) {
    auto p = params(24);
    p.axis = Vector3d(1, 0, 0);
    p.thin = thin;
    p.clamp_particle = 0;
    core::RibbonChain chain(p);
    chain.reset(Isometry3d::Identity());
    for (int i = 0; i < 4000; ++i) chain.step(kDt, Isometry3d::Identity());
    return chain.tip_pose().translation().z();
  };
  EXPECT_GT(sag(Vector3d(0, 0, 1)), 3 * sag(Vector3d(0, 1, 0)));
}

// Si la pinza se traslada, la punta acaba trasladada lo mismo y la brida conserva su longitud
TEST(RibbonChain, FollowsTheClamp)
{
  auto p = params(6);
  p.gravity.setZero();
  core::RibbonChain chain(p);
  chain.reset(Isometry3d::Identity());
  const Isometry3d start = chain.tip_pose();
  const Vector3d shift(0.2, -0.1, 0.05);
  for (int i = 1; i <= 200; ++i) chain.step(kDt, pose(shift * (static_cast<double>(i) / 200)));
  for (int i = 0; i < 1000; ++i) chain.step(kDt, pose(shift));
  EXPECT_LE((chain.tip_pose().translation() - (start.translation() + shift)).norm(), 1e-3);
  EXPECT_LE(max_length_error(chain), 1e-3 * chain.segment_length());
}

// Un giro brusco de la pinza flexiona la brida y después la devuelve a recto (la flexión es elástica)
TEST(RibbonChain, WhipsAndSettles)
{
  auto p = params(24);
  p.gravity.setZero();
  p.clamp_particle = 0;
  core::RibbonChain chain(p);
  chain.reset(Isometry3d::Identity());
  Isometry3d turned = Isometry3d::Identity();
  turned.linear() = Eigen::AngleAxisd(0.5, Vector3d::UnitX()).toRotationMatrix();
  double max_lag = 0;
  const Vector3d straight_tip = turned * (p.axis * p.length);
  for (int i = 1; i <= 100; ++i) {
    Isometry3d t = Isometry3d::Identity();
    t.linear() = Eigen::AngleAxisd(0.5 * i / 100, Vector3d::UnitX()).toRotationMatrix();
    chain.step(kDt, t);
    max_lag = std::max(max_lag, (chain.tip_pose().translation() - t * (p.axis * p.length)).norm());
  }
  EXPECT_GT(max_lag, 1e-3);  // la punta se retrasa respecto a una cinta rígida
  for (int i = 0; i < 4000; ++i) chain.step(kDt, turned);
  EXPECT_LE((chain.tip_pose().translation() - straight_tip).norm(), 5e-3);
}

TEST(RibbonChain, RejectsInvalidParameters)
{
  auto p = params(6);
  p.segments = 1;
  EXPECT_THROW(core::RibbonChain{p}, std::invalid_argument);
  p = params(6);
  p.thickness = 1.0;  // más gruesa que ancha
  EXPECT_THROW(core::RibbonChain{p}, std::invalid_argument);
  p = params(6);
  p.thin = p.axis;
  EXPECT_THROW(core::RibbonChain{p}, std::invalid_argument);
  p = params(6);
  p.clamp_particle = 7;
  EXPECT_THROW(core::RibbonChain{p}, std::invalid_argument);
}

}  // namespace stonefish_net::test
