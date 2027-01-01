#include <gtest/gtest.h>

#include "robot_lab_controller/sidestep.hpp"

using robot_lab_controller::sidestepLine;
using robot_lab_controller::sidestepVelocity;

TEST(Sidestep, WalksStraightToThePointWithoutTurning)
{
  // The point lies 0.1 m to the left of a robot that faces +y.
  const auto left = sidestepVelocity(1.0, 2.0, M_PI_2, 0.9, 2.0, 0.3);
  EXPECT_NEAR(left.x, 0.0, 1e-9);
  EXPECT_NEAR(left.y, 0.3, 1e-9);
  const auto back = sidestepVelocity(0.0, 0.0, 0.0, -0.1, -0.1, 0.3);
  EXPECT_NEAR(std::hypot(back.x, back.y), 0.3, 1e-9);
  EXPECT_LT(back.x, 0.0);
  EXPECT_LT(back.y, 0.0);
}

TEST(Sidestep, StandsAtThePoint)
{
  const auto still = sidestepVelocity(1.0, 1.0, 0.5, 1.0, 1.0, 0.3);
  EXPECT_DOUBLE_EQ(still.x, 0.0);
  EXPECT_DOUBLE_EQ(still.y, 0.0);
}

TEST(Sidestep, LineEndsAtThePointInSmallSteps)
{
  const auto points = sidestepLine(0.0, 0.0, 0.3, 0.0, 0.05);
  ASSERT_GE(points.size(), 6u);
  EXPECT_DOUBLE_EQ(points.back().x, 0.3);
  EXPECT_LE(points.front().x, 0.05 + 1e-9);
  EXPECT_EQ(sidestepLine(0.0, 0.0, 0.0, 0.0, 0.05).size(), 1u);
}
