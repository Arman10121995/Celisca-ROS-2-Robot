// Any Nav2 controller with the goal latch of GoalLatchingRPP
// (goal_latching_rpp.cpp): once the robot has been within the goal checker's
// XY tolerance of the current goal, the controller is told the tolerance
// plus ``goal_latch_release`` and the checker's XY is re-latched every cycle,
// through Humble's per-replan checker reset.  MPPI's critics switch to the
// final heading inside that tolerance (utils::withinPositionGoalTolerance),
// so it gets the same "finish the heading" phase RPP does.
//
// The controller named by ``inner_plugin`` is loaded through pluginlib and
// configured under this plugin's name, so it reads its usual parameters.
// Composition rather than a subclass: MPPI's members are xtensor types built
// with its own compile options, which a subclass compiled here would not
// share.
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "robot_lab_controller/goal_latch.hpp"
#include "robot_lab_controller/widened_tolerance.hpp"
#include "tf2/utils.h"

namespace robot_lab_controller
{

class GoalLatching : public nav2_core::Controller
{
public:
  GoalLatching()
  : loader_("nav2_core", "nav2_core::Controller") {}

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    logger_ = node->get_logger();
    tf_ = tf;
    std::string inner;
    double release = 0.15;
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin", rclcpp::ParameterValue(std::string("")));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_latch_release", rclcpp::ParameterValue(release));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_latch_transform_timeout", rclcpp::ParameterValue(0.1));
    node->get_parameter(name + ".inner_plugin", inner);
    node->get_parameter(name + ".goal_latch_release", release);
    node->get_parameter(name + ".goal_latch_transform_timeout", transform_timeout_);
    if (inner.empty()) {
      throw std::runtime_error(name + ".inner_plugin must name the controller to wrap");
    }
    latch_ = GoalLatch(release);
    inner_ = loader_.createSharedInstance(inner);
    inner_->configure(parent, name, tf, costmap_ros);
    RCLCPP_INFO(logger_, "%s: %s with the goal latch", name.c_str(), inner.c_str());
  }

  void cleanup() override {inner_->cleanup();}

  void activate() override
  {
    latch_.reset();
    inner_->activate();
  }

  void deactivate() override {inner_->deactivate();}

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (!path.poses.empty()) {
      goal_ = path.poses.back();
      goal_.header.frame_id = path.header.frame_id;
      const auto & pose = goal_.pose;
      latch_.setGoal(pose.position.x, pose.position.y, tf2::getYaw(pose.orientation));
      has_goal_ = true;
    }
    inner_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist vel_tolerance;
    if (!goal_checker || !has_goal_ ||
      !goal_checker->getTolerances(pose_tolerance, vel_tolerance))
    {
      return inner_->computeVelocityCommands(pose, velocity, goal_checker);
    }
    geometry_msgs::msg::PoseStamped goal = goal_;
    goal.header.stamp = rclcpp::Time(0);
    geometry_msgs::msg::PoseStamped goal_here;
    if (!nav2_util::transformPoseInTargetFrame(
        goal, goal_here, *tf_, pose.header.frame_id, transform_timeout_))
    {
      return inner_->computeVelocityCommands(pose, velocity, goal_checker);
    }
    const bool was_latched = latch_.latched();
    const double xy = latch_.update(
      std::hypot(
        goal_here.pose.position.x - pose.pose.position.x,
        goal_here.pose.position.y - pose.pose.position.y),
      pose_tolerance.position.x);
    if (latch_.latched()) {
      geometry_msgs::msg::Pose at_goal = goal_here.pose;
      at_goal.orientation = pose.pose.orientation;
      goal_checker->isGoalReached(at_goal, goal_here.pose, velocity);
    }
    if (latch_.latched() != was_latched) {
      RCLCPP_INFO(
        logger_, "Goal position %s: turning to the goal heading within %.2f m",
        latch_.latched() ? "reached" : "left", xy);
    }
    WidenedTolerance widened(goal_checker, xy);
    return inner_->computeVelocityCommands(pose, velocity, &widened);
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    inner_->setSpeedLimit(speed_limit, percentage);
  }

private:
  // The loader outlives the instance it created (members destroy in reverse).
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  std::shared_ptr<nav2_core::Controller> inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Logger logger_{rclcpp::get_logger("GoalLatching")};
  geometry_msgs::msg::PoseStamped goal_;
  bool has_goal_{false};
  double transform_timeout_{0.1};
  GoalLatch latch_;
};

}  // namespace robot_lab_controller

PLUGINLIB_EXPORT_CLASS(robot_lab_controller::GoalLatching, nav2_core::Controller)
