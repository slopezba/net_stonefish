#include <gtest/gtest.h>

#include "stonefish_net/core/tension.hpp"

namespace stonefish_net::test
{

TEST(Tension, SlackAndRestLengthHaveNoForce)
{
  EXPECT_DOUBLE_EQ(core::tension_magnitude(-0.01, 2., 2000., 20., 60.), 0.);
  EXPECT_DOUBLE_EQ(core::tension_magnitude(0., 2., 2000., 20., 60.), 0.);
}

TEST(Tension, GrowsWithExcessAndDampsOnlySeparation)
{
  EXPECT_DOUBLE_EQ(core::tension_magnitude(0.01, 0., 2000., 20., 60.), 20.);
  EXPECT_DOUBLE_EQ(core::tension_magnitude(0.02, 0., 2000., 20., 60.), 40.);
  EXPECT_DOUBLE_EQ(core::tension_magnitude(0.01, 0.5, 2000., 20., 60.), 30.);
  EXPECT_DOUBLE_EQ(core::tension_magnitude(0.01, -0.5, 2000., 20., 60.), 20.);
}

TEST(Tension, PullsBothGraspsWithEqualOppositeForcesAndSaturates)
{
  const auto direction = Eigen::Vector3d(3., 4., 0.).normalized();
  const double magnitude = core::tension_magnitude(0.10, 2., 2000., 20., 60.);
  const auto [left, right] = core::tension_forces(direction, magnitude);
  EXPECT_DOUBLE_EQ(magnitude, 60.);
  EXPECT_DOUBLE_EQ(left.dot(direction), magnitude);
  EXPECT_EQ(left, -right);
}

}  // namespace stonefish_net::test
