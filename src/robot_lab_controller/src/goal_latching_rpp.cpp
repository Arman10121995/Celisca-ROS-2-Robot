// Nav2 Humble Regulated Pure Pursuit that keeps turning to the goal heading
// once it has reached the goal's position (Nav2 Jazzy's ``stateful`` RPP).
//
// Humble's RPP rotates to the goal heading only while the carrot is within
// the goal checker's XY tolerance.  On 2026-12-06 Isaac Bumperbot sat 0.03-
// 0.07 m from goal B with a 0.07 m tolerance: whenever the estimate wobbled
// past 0.07 m, RPP turned to face the goal point a few centimetres away
// instead, swung through the goal heading for 70 s and was aborted by the
// progress checker.  This plugin hands RPP a goal checker whose XY tolerance
// is widened by ``goal_latch_release`` (0.15 m) after the robot has once been
// inside the real tolerance of the current goal.  The real checker still
// decides when the goal is reached, but Humble's controller server resets it
// with every new path (the 1 Hz replan), so its ``stateful`` XY latch lasts
// at most a second: a robot that turned at 0.074 m (by truth) from a 0.07 m
// goal never satisfied XY again and the progress checker aborted it (MuJoCo,
// 2026-12-06).  While latched, every cycle re-latches the checker's XY by
// asking it about the robot's heading at the goal position.  The server's
// own check follows this call in the same control cycle.
#include <cmath>
#include <memory>
#include <string>

#include "nav2_core/goal_checker.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_lab_controller/goal_latch.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"

namespace robot_lab_controller
{

namespace
{

// The real goal checker with a different XY tolerance reported to RPP.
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

}  // namespace

class GoalLatchingRPP : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    Base::configure(parent, name, tf, costmap_ros);
    auto node = parent.lock();
    double release = 0.15;
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_latch_release", rclcpp::ParameterValue(release));
    node->get_parameter(name + ".goal_latch_release", release);
    latch_ = GoalLatch(release);
  }

  void activate() override
  {
    latch_.reset();
    Base::activate();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (!path.poses.empty()) {
      const auto & goal = path.poses.back().pose;
      latch_.setGoal(goal.position.x, goal.position.y, tf2::getYaw(goal.orientation));
    }
    Base::setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist vel_tolerance;
    if (!goal_checker || global_plan_.poses.empty() ||
      !goal_checker->getTolerances(pose_tolerance, vel_tolerance))
    {
      return Base::computeVelocityCommands(pose, velocity, goal_checker);
    }
    geometry_msgs::msg::PoseStamped goal = global_plan_.poses.back();
    goal.header.frame_id = global_plan_.header.frame_id;
    goal.header.stamp = rclcpp::Time(0);
    geometry_msgs::msg::PoseStamped goal_here;
    if (!nav2_util::transformPoseInTargetFrame(
        goal, goal_here, *tf_, pose.header.frame_id,
        tf2::durationToSec(transform_tolerance_)))
    {
      return Base::computeVelocityCommands(pose, velocity, goal_checker);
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
    return Base::computeVelocityCommands(pose, velocity, &widened);
  }

private:
  GoalLatch latch_;
};

}  // namespace robot_lab_controller

PLUGINLIB_EXPORT_CLASS(robot_lab_controller::GoalLatchingRPP, nav2_core::Controller)
