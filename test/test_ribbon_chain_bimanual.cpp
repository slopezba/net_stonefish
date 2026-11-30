#include <gtest/gtest.h>

#include "stonefish_net/core/ribbon_chain.hpp"

namespace stonefish_net::test
{
namespace
{
using Eigen::Isometry3d;
using Eigen::Vector3d;
constexpr double kDt = 0.005;

core::RibbonParams params()
{
  core::RibbonParams p;
  p.segments = 24;
  p.axis = Vector3d::UnitX();
  p.thin = Vector3d::UnitZ();
  p.thin_bending_scale = 10.;
  return p;
}

std::vector<Isometry3d> poses(double distance)
{
  std::vector<Isometry3d> clamps(2, Isometry3d::Identity());
  clamps.back().translation().x() = distance;
  return clamps;
}

void expect_lengths(const core::RibbonChain& chain, double tolerance)
{
  const auto& x = chain.positions();
  for (std::size_t i = 0; i + 1 < x.size(); ++i) {
    EXPECT_NEAR((x[i + 1] - x[i]).norm(), chain.segment_length(), tolerance) << "tramo " << i;
  }
}
}  // namespace

TEST(RibbonChainBimanual, ExactSlackArcAndStableRest)
{
  core::RibbonChain chain(params(), {{0, 1}, {20, 1}});
  const auto clamps = poses(0.439);
  chain.reset(clamps);
  const double ds = chain.segment_length();
  EXPECT_NEAR(chain.span_arc_length(), 18 * ds, 1e-12);
  EXPECT_NEAR(chain.span_chord(), 0.439 - 2 * ds, 1e-12);
  EXPECT_GT(chain.positions()[10].z(), 0.05);
  EXPECT_NEAR(chain.tip_pose().translation().x(), 0.439 + 4 * ds, 1e-12);
  expect_lengths(chain, 1e-12);
  for (int i = 0; i < 800; ++i) {
    chain.step(kDt, clamps);
    if (i % 40 == 0) expect_lengths(chain, 1e-3 * ds);
  }
  const auto settled = chain.positions();
  for (int i = 0; i < 200; ++i) chain.step(kDt, clamps);
  for (std::size_t i = 0; i < settled.size(); ++i) {
    EXPECT_TRUE(chain.particle_pose(static_cast<int>(i)).matrix().allFinite());
    EXPECT_LT((settled[i] - chain.positions()[i]).norm(), 2e-3);
  }
  EXPECT_TRUE(chain.particle_pose(0).isApprox(clamps.front(), 1e-12));
  expect_lengths(chain, 1e-3 * ds);
}

TEST(RibbonChainBimanual, OverextendedSpanDrawsStraightAtRestLength)
{
  core::RibbonChain chain(params(), {{0, 1}, {20, 1}});
  chain.reset(poses(0.439));
  const auto extended = poses(0.55);
  for (int i = 0; i < 100; ++i) chain.step(kDt, extended);
  EXPECT_GT(chain.span_chord(), chain.span_arc_length());
  for (int i = 0; i < chain.params().segments; ++i) {
    ASSERT_TRUE(chain.segment_pose(i).matrix().allFinite());
    const auto [start, end] = chain.segment_endpoints(i);
    EXPECT_NEAR((end - start).norm(), chain.segment_length(), 1e-3 * chain.segment_length());
    if (i == 0 || i >= 19) continue;
    EXPECT_NEAR(start.z(), 0., 1e-12);
    EXPECT_NEAR(end.z(), 0., 1e-12);
  }
  for (int i = 0; i < 100; ++i) chain.step(kDt, poses(0.439));
  EXPECT_LT(chain.span_chord(), chain.span_arc_length());
  EXPECT_GT(chain.positions()[10].z(), 0.);
  expect_lengths(chain, 1e-3 * chain.segment_length());
}

}  // namespace stonefish_net::test
