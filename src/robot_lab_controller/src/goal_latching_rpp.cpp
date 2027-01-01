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
//
// ``sidestep_speed`` (m/s, 0 = off) is for walkers that do not turn on the
// spot but can step sideways.  Following a curve, they pass the end of the
// path 0.11-0.16 m to one side and cannot correct that any more (hill
// missions, 2027-01-01).  Within ``sidestep_distance`` of the end such a robot
// keeps its heading and walks straight to it, as long as its footprint is
// free along that line; otherwise it follows the path as usual.
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "nav2_core/goal_checker.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_lab_controller/goal_latch.hpp"
#include "robot_lab_controller/sidestep.hpp"
#include "robot_lab_controller/widened_tolerance.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"

namespace robot_lab_controller
{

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
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".sidestep_speed", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".sidestep_distance", rclcpp::ParameterValue(0.35));
    node->get_parameter(name + ".sidestep_speed", sidestep_speed_);
    node->get_parameter(name + ".sidestep_distance", sidestep_distance_);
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
    geometry_msgs::msg::TwistStamped step;
    if (!use_rotate_to_heading_ && sidestep_speed_ > 0.0 && sidestep(pose, step)) {
      return step;
    }
    // A robot that does not turn to the goal heading has nothing to latch.
    if (!use_rotate_to_heading_ || !goal_checker || global_plan_.poses.empty() ||
      !goal_checker->getTolerances(pose_tolerance, vel_tolerance))
    {
      return Base::computeVelocityCommands(pose, velocity, goal_checker);
    }
    geometry_msgs::msg::PoseStamped goal_here;
    if (!goalIn(pose.header.frame_id, goal_here)) {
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
  // The end of the path in another frame, at the newest transform.
  bool goalIn(const std::string & frame, geometry_msgs::msg::PoseStamped & goal_here)
  {
    geometry_msgs::msg::PoseStamped goal = global_plan_.poses.back();
    goal.header.frame_id = global_plan_.header.frame_id;
    goal.header.stamp = rclcpp::Time(0);
    return nav2_util::transformPoseInTargetFrame(
      goal, goal_here, *tf_, frame, tf2::durationToSec(transform_tolerance_));
  }

  // The velocity straight to the end of the path, when that is near and free.
  bool sidestep(
    const geometry_msgs::msg::PoseStamped & pose, geometry_msgs::msg::TwistStamped & command)
  {
    geometry_msgs::msg::PoseStamped goal;
    if (global_plan_.poses.empty() || !goalIn(pose.header.frame_id, goal)) {
      return false;
    }
    const auto & from = pose.pose.position;
    const auto & to = goal.pose.position;
    if (std::hypot(to.x - from.x, to.y - from.y) > sidestep_distance_) {
      return false;
    }
    const double yaw = tf2::getYaw(pose.pose.orientation);
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      for (const auto & p :
        sidestepLine(from.x, from.y, to.x, to.y, costmap_->getResolution()))
      {
        if (inCollision(p.x, p.y, yaw)) {
          return false;
        }
      }
    }
    const auto v = sidestepVelocity(from.x, from.y, yaw, to.x, to.y, sidestep_speed_);
    command.header = pose.header;
    command.twist.linear.x = v.x;
    command.twist.linear.y = v.y;
    return true;
  }

  double sidestep_speed_{0.0}, sidestep_distance_{0.35};
  GoalLatch latch_;
};

}  // namespace robot_lab_controller

PLUGINLIB_EXPORT_CLASS(robot_lab_controller::GoalLatchingRPP, nav2_core::Controller)
