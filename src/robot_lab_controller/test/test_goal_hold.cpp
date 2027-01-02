#include <gtest/gtest.h>

#include "robot_lab_controller/goal_hold.hpp"

using robot_lab_controller::GoalHold;
using robot_lab_controller::holdTurn;

TEST(GoalHold, StepsFromTheToleranceUntilHalfOfIt)
{
  GoalHold hold;
  EXPECT_FALSE(hold.update(0.11, 0.12));
  EXPECT_TRUE(hold.update(0.13, 0.12));
  EXPECT_TRUE(hold.update(0.08, 0.12));
  EXPECT_FALSE(hold.update(0.06, 0.12));
  EXPECT_FALSE(hold.update(0.11, 0.12));
}

TEST(GoalHold, ForgetsTheLastGoal)
{
  GoalHold hold;
  hold.update(0.2, 0.12);
  hold.reset();
  EXPECT_FALSE(hold.update(0.1, 0.12));
}

TEST(GoalHold, TurnEndsWithinHalfTheHeadingTolerance)
{
  EXPECT_DOUBLE_EQ(holdTurn(0.8, 1.0, 0.35), 0.8);
  EXPECT_DOUBLE_EQ(holdTurn(-0.8, -0.2, 0.35), -0.8);
  EXPECT_DOUBLE_EQ(holdTurn(0.8, 0.17, 0.35), 0.0);
  EXPECT_DOUBLE_EQ(holdTurn(0.8, 2.0 * M_PI - 0.1, 0.35), 0.0);
}
