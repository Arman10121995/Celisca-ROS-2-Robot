#include <gtest/gtest.h>

#include "robot_lab_controller/goal_poses.hpp"

using robot_lab_controller::GoalPose;
using robot_lab_controller::goalPoses;

TEST(GoalPoses, EqualRoomPrefersTheGoalPointAndTheNearestHeading)
{
  const auto poses = goalPoses({1.0, 2.0, 0.5}, 4, 0.05, [](const GoalPose &) {return 0.1;});
  ASSERT_EQ(poses.size(), 4u * 9u);
  EXPECT_DOUBLE_EQ(poses[0].yaw, 0.5);
  EXPECT_NEAR(std::abs(std::cos(poses[1].yaw - 0.5)), 0.0, 1e-9);
  EXPECT_NEAR(poses[3].yaw, 0.5 + M_PI, 1e-9);
  for (int k = 0; k < 4; ++k) {
    EXPECT_DOUBLE_EQ(poses[k].x, 1.0);
    EXPECT_DOUBLE_EQ(poses[k].y, 2.0);
  }
}

TEST(GoalPoses, TheRoomiestComesFirstAndPosesThatDoNotFitAreLeftOut)
{
  // An obstacle below y = 0: room grows with y.
  const auto poses = goalPoses({0.0, 0.0, 0.0}, 2, 0.1, [](const GoalPose & p) {return p.y;});
  ASSERT_FALSE(poses.empty());
  EXPECT_NEAR(poses[0].y, 0.1, 1e-9);
  for (const auto & pose : poses) {
    EXPECT_GE(pose.y, 0.0);
    EXPECT_LE(std::hypot(pose.x, pose.y), 0.1 + 1e-9);
  }
}

TEST(GoalPoses, NoShiftStaysAtTheGoal)
{
  EXPECT_EQ(goalPoses({0.0, 0.0, 0.0}, 12, 0.0, [](const GoalPose &) {return 0.0;}).size(), 12u);
}
