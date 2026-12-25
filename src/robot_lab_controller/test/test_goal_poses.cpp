#include <gtest/gtest.h>

#include "robot_lab_controller/goal_poses.hpp"

using robot_lab_controller::GoalPose;
using robot_lab_controller::blockedPoses;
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

TEST(BlockedPoses, CountsMidpointsButNotThePosesTheRobotStartsIn)
{
  const std::vector<GoalPose> path{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  const auto free_outside = [](double from, double to) {
      return [from, to](const GoalPose & p) {return p.x < from || p.x > to;};
    };
  EXPECT_EQ(blockedPoses(path, free_outside(5.0, 6.0)), 0);
  EXPECT_EQ(blockedPoses(path, free_outside(1.4, 1.6)), 1);
  EXPECT_EQ(blockedPoses(path, free_outside(0.9, 1.6)), 2);
  EXPECT_EQ(blockedPoses(path, free_outside(-1.0, 0.6)), 0);
}

TEST(BlockedPoses, MidpointHeadingTakesTheShortWayRound)
{
  const std::vector<GoalPose> path{{0.0, 0.0, 3.0}, {1.0, 0.0, -3.0}};
  double middle = 0.0;
  blockedPoses(
    path, [&](const GoalPose & p) {
      if (p.x == 0.5) {
        middle = p.yaw;
      }
      return true;
    });
  EXPECT_NEAR(std::cos(middle), -1.0, 1e-9);
}
