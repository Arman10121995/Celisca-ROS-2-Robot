#include <gtest/gtest.h>

#include "robot_lab_controller/closest_approach.hpp"

using robot_lab_controller::ClosestApproach;

// Walk along y = offset towards (0, 0) at 0.02 m per step of 0.05 s and
// return the distance at which the approach counts as finished.
static double walk(ClosestApproach & approach, double offset, double tolerance = 0.15)
{
  double t = 0.0;
  for (double x = -1.0; x < 1.0; x += 0.02, t += 0.05) {
    if (approach.update(x, offset, 0.0, 0.0, tolerance, t)) {
      return std::hypot(x, offset);
    }
  }
  return -1.0;
}

TEST(ClosestApproach, WalksOnInsideTheTolerance)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.14, 0.0, 0.0, 0.0, 0.15, 0.0));
  EXPECT_TRUE(approach.arriving());
  approach.reset();
  EXPECT_LE(walk(approach, 0.0), 0.05);
}

TEST(ClosestApproach, StopsWhereTheGoalIsPassed)
{
  ClosestApproach approach;
  const double distance = walk(approach, 0.10);
  EXPECT_GT(distance, 0.10);
  EXPECT_LT(distance, 0.125);
}

TEST(ClosestApproach, OutsideTheToleranceIsNotReached)
{
  ClosestApproach approach;
  EXPECT_DOUBLE_EQ(walk(approach, 0.20), -1.0);
}

TEST(ClosestApproach, ARobotThatStopsIsDoneAfterASecond)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.10, 0.0, 0.0, 0.0, 0.15, 10.0));
  EXPECT_FALSE(approach.update(-0.10, 0.0, 0.0, 0.0, 0.15, 10.9));
  EXPECT_TRUE(approach.update(-0.10, 0.0, 0.0, 0.0, 0.15, 11.1));
}

TEST(ClosestApproach, AReplanThatMovesTheEndDoesNotSendTheRobotOffAgain)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.12, 0.0, 0.0, 0.0, 0.15, 0.0));
  // The same end, give or take a few centimetres.
  EXPECT_FALSE(approach.update(-0.10, 0.0, 0.02, 0.0, 0.15, 0.05));
  EXPECT_TRUE(approach.update(-0.09, 0.0, 0.0, 0.10, 0.15, 0.1));
}

TEST(ClosestApproach, AnotherGoalStartsAnew)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.12, 0.0, 0.0, 0.0, 0.15, 0.0));
  EXPECT_FALSE(approach.update(-0.12, 0.0, 3.0, 0.0, 0.15, 0.1));
  EXPECT_FALSE(approach.arriving());
  EXPECT_FALSE(approach.update(2.9, 0.0, 3.0, 0.0, 0.15, 70.0));
  EXPECT_TRUE(approach.update(2.96, 0.0, 3.0, 0.0, 0.15, 70.1));
}

TEST(ClosestApproach, AnApproachGivenUpOutsideTheToleranceIsForgotten)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.12, 0.0, 0.0, 0.0, 0.15, 0.0));
  // Cancelled there and moved; a minute later a goal 0.2 m beside the last one.
  EXPECT_FALSE(approach.update(-0.30, 0.0, 0.0, 0.2, 0.15, 60.0));
  EXPECT_FALSE(approach.arriving());
}

TEST(ClosestApproach, AnApproachBrokenOffWithinTheToleranceIsNotWalkedAgain)
{
  ClosestApproach approach;
  // The controller gave up for a collision ahead; after the recovery the new
  // path ends elsewhere near the goal (B2 beside an obstacle, 2027-01-01).
  EXPECT_FALSE(approach.update(-0.12, 0.0, 0.0, 0.0, 0.15, 0.0));
  EXPECT_TRUE(approach.update(-0.13, 0.0, 0.0, 0.10, 0.15, 5.0));
}

TEST(ClosestApproach, AFarGoalAfterABrokenOffApproachStartsAnew)
{
  ClosestApproach approach;
  EXPECT_FALSE(approach.update(-0.12, 0.0, 0.0, 0.0, 0.15, 0.0));
  EXPECT_FALSE(approach.update(-0.12, 0.0, 3.0, 0.0, 0.15, 5.0));
  EXPECT_FALSE(approach.arriving());
}
