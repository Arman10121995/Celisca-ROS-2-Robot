#ifndef ROBOT_LAB_CONTROLLER__WIDENED_TOLERANCE_HPP_
#define ROBOT_LAB_CONTROLLER__WIDENED_TOLERANCE_HPP_

#include <memory>
#include <string>

#include "nav2_core/goal_checker.hpp"

namespace robot_lab_controller
{

// The real goal checker with a different XY tolerance reported to the controller
// (Regulated Pure Pursuit and MPPI critics read it to switch to the final
// heading).
class WidenedTolerance : public nav2_core::GoalChecker
{
public:
  WidenedTolerance(nav2_core::GoalChecker * checker, double xy)
  : checker_(checker), xy_(xy) {}

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override
  {
    return checker_->isGoalReached(query_pose, goal_pose, velocity);
  }

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance) override
  {
    if (!checker_->getTolerances(pose_tolerance, vel_tolerance)) {
      return false;
    }
    pose_tolerance.position.x = xy_;
    pose_tolerance.position.y = xy_;
    return true;
  }

private:
  nav2_core::GoalChecker * checker_;
  double xy_;
};

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__WIDENED_TOLERANCE_HPP_
