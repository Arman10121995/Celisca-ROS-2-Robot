#include <gtest/gtest.h>

#include "robot_lab_controller/goal_latch.hpp"

using robot_lab_controller::GoalLatch;

TEST(GoalLatch, WidensOnlyAfterReachingThePosition)
{
  GoalLatch latch(0.15);
  latch.setGoal(1.0, 2.0, 0.5);
  EXPECT_DOUBLE_EQ(latch.update(0.08, 0.07), 0.07);
  EXPECT_DOUBLE_EQ(latch.update(0.06, 0.07), 0.22);
  // The 2026-12-06 Isaac wobble: back out past the tolerance, still latched.
  EXPECT_DOUBLE_EQ(latch.update(0.075, 0.07), 0.22);
  EXPECT_TRUE(latch.latched());
}

TEST(GoalLatch, ReleasesWhenClearlyAway)
{
  GoalLatch latch(0.15);
  latch.setGoal(0.0, 0.0, 0.0);
  latch.update(0.05, 0.07);
  EXPECT_DOUBLE_EQ(latch.update(0.23, 0.07), 0.07);
  EXPECT_FALSE(latch.latched());
}

TEST(GoalLatch, SameGoalReplanKeepsANewGoalReleases)
{
  GoalLatch latch(0.15);
  latch.setGoal(0.0, 0.0, 0.0);
  latch.update(0.05, 0.07);
  latch.setGoal(0.03, 0.0, 2.0 * M_PI);  // the 1 Hz replan of the same goal
  EXPECT_TRUE(latch.latched());
  latch.setGoal(0.5, 0.0, 0.0);
  EXPECT_FALSE(latch.latched());
  latch.update(0.05, 0.07);
  latch.setGoal(0.5, 0.0, 1.0);  // same position, new heading
  EXPECT_FALSE(latch.latched());
}

