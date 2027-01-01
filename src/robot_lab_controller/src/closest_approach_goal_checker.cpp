// A Nav2 goal checker for position goals of robots that turn only while
// walking: the robot keeps going inside the XY tolerance until it is as near
// to the path's end as it gets.
//
// Nav2's SimpleGoalChecker stops the robot as soon as it enters the
// tolerance.  AnyPosePlanner may end the path 0.10 m from the goal, and the
// dogs then stopped 0.15 m before that end: 0.25 m from the goal by their own
// estimate, the whole allowance, in the three hill missions they still failed
// with a good estimate (MuJoCo, 2026-12-31).
#include <algorithm>
#include <limits>
#include <memory>
#include <string>

#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_lab_controller/closest_approach.hpp"

namespace robot_lab_controller
{

class ClosestApproachGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>/*costmap_ros*/) override
  {
    auto node = parent.lock();
    clock_ = node->get_clock();
    logger_ = node->get_logger();
    const auto parameter = [&](const std::string & name, double value) {
        nav2_util::declare_parameter_if_not_declared(
          node, plugin_name + "." + name, rclcpp::ParameterValue(value));
        return node->get_parameter(plugin_name + "." + name).as_double();
      };
    tolerance_ = parameter("xy_goal_tolerance", 0.25);
    close_ = std::min(parameter("close_distance", 0.05), tolerance_);
    const double rise = parameter("moving_away", 0.01);
    approach_ = ClosestApproach(close_, rise, parameter("patience", 1.0));
  }

  // The controller server calls this for every new path too, the 1 Hz replans
  // of one goal included, so the approach under way is kept; ClosestApproach
  // itself tells another goal from a replan.
  void reset() override {}

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & /*velocity*/) override
  {
    const bool reached = approach_.update(
      query_pose.position.x, query_pose.position.y, goal_pose.position.x, goal_pose.position.y,
      tolerance_, clock_->now().seconds());
    if (reached) {
      RCLCPP_INFO(
        logger_, "Goal reached: stopping %.2f m from the end of the path",
        std::hypot(
          goal_pose.position.x - query_pose.position.x,
          goal_pose.position.y - query_pose.position.y));
    }
    return reached;
  }

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance) override
  {
    const double unmeasured = std::numeric_limits<double>::lowest();
    // Within this distance a follower turns to the goal heading instead of
    // walking on, so it is told the distance at which the approach ends.
    pose_tolerance.position.x = close_;
    pose_tolerance.position.y = close_;
    pose_tolerance.position.z = unmeasured;
    // Any heading will do.
    pose_tolerance.orientation.x = 0.0;
    pose_tolerance.orientation.y = 0.0;
    pose_tolerance.orientation.z = 1.0;
    pose_tolerance.orientation.w = 0.0;
    vel_tolerance.linear.x = unmeasured;
    vel_tolerance.linear.y = unmeasured;
    vel_tolerance.linear.z = unmeasured;
    vel_tolerance.angular.x = unmeasured;
    vel_tolerance.angular.y = unmeasured;
    vel_tolerance.angular.z = unmeasured;
    return true;
  }

private:
  double tolerance_{0.25};
  double close_{0.05};
  ClosestApproach approach_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("closest_approach_goal_checker")};
};

}  // namespace robot_lab_controller

PLUGINLIB_EXPORT_CLASS(robot_lab_controller::ClosestApproachGoalChecker, nav2_core::GoalChecker)
