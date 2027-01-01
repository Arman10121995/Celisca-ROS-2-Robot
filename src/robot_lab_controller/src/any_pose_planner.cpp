// A Nav2 global planner for position goals of robots that turn only while
// walking forward (motion_model forward_arc).
//
// Hybrid-A* plans to a pose.  A forward-arc robot's goal checker ignores the
// heading, but the search still had to arrive at the requested one, at the
// exact point.  Beside an obstacle that often fails: the Unitree B2 (1.1 x
// 0.5 m) does not fit at goals 0.30 m from an edge, while poses at most 0.10 m
// away plan in 0.04 s (generated_hills_legged, 2026-12-25).  This planner asks
// ``inner_plugin`` for the requested pose when the robot has 0.10 m of room
// there, otherwise for the poses within ``goal_shift`` metres with the most
// room, for at most ``pose_budget`` seconds, and keeps the pose that worked for
// the replans to the same goal.  Nav2's goal checker measures to the end of the path, so the
// shift adds to the goal tolerance.
//
// The inner planner is configured under this plugin's name, so it reads its
// usual parameters.  Its ``max_planning_time`` bounds each pose.
//
// Each plan is checked again where it really runs.  Nav2 1.1.20 checks the
// curve at the end of a Hybrid-A* path with every point rounded down to its
// cell, then returns the unrounded points: up to a cell (0.1 m on the terrain
// maps) further along x and y.  Such a curve cut 0.09 m into a blocked corner,
// where the controller stopped the Unitree Go2 for "collision ahead" on every
// run (2026-12-25).  A plan that does not fit gives way to the next pose; when
// none fits, the one with the fewest blocked points is used.
//
// A robot that walks on to the end of a path beside an obstacle can come too
// near to it for the next plan.  Within ``arrived_distance`` of that end the
// failed replan then ends the path where the robot stands, which the goal
// checker accepts, instead of aborting the goal (A1, 0.05 m from its goal,
// 2027-01-01).
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "robot_lab_controller/goal_poses.hpp"
#include "tf2/utils.h"

namespace robot_lab_controller
{

class AnyPosePlanner : public nav2_core::GlobalPlanner
{
public:
  AnyPosePlanner()
  : loader_("nav2_core", "nav2_core::GlobalPlanner") {}

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    logger_ = node->get_logger();
    std::string inner;
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin", rclcpp::ParameterValue(std::string("")));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_headings", rclcpp::ParameterValue(36));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_shift", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".pose_budget", rclcpp::ParameterValue(10.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".arrived_distance", rclcpp::ParameterValue(0.0));
    node->get_parameter(name + ".arrived_distance", arrived_);
    node->get_parameter(name + ".inner_plugin", inner);
    node->get_parameter(name + ".goal_headings", headings_);
    node->get_parameter(name + ".goal_shift", shift_);
    node->get_parameter(name + ".pose_budget", budget_);
    if (inner.empty()) {
      throw std::runtime_error(name + ".inner_plugin must name the planner to wrap");
    }
    if (headings_ < 1) {
      throw std::runtime_error(name + ".goal_headings must be at least 1");
    }
    costmap_ros_ = costmap_ros;
    inner_ = loader_.createSharedInstance(inner);
    inner_->configure(parent, name, tf, costmap_ros);
    RCLCPP_INFO(logger_, "%s: %s to the goal or a pose within %.2f m of it", name.c_str(), inner.c_str(), shift_);
  }

  void cleanup() override {inner_->cleanup();}
  void activate() override {inner_->activate();}
  void deactivate() override {inner_->deactivate();}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    const auto began = std::chrono::steady_clock::now();
    const GoalPose wanted{goal.pose.position.x, goal.pose.position.y, tf2::getYaw(goal.pose.orientation)};
    if (goal.header.frame_id != goal_.header.frame_id || goal.pose != goal_.pose) {
      goal_ = goal;
      known_ = planned_ = false;
    }
    nav_msgs::msg::Path path;
    bool failed = planned_ && !known_;
    if (known_) {
      path = plan(start, goal, used_);
      // Do not search again on every replan when no pose fitted last time.
      if (!path.poses.empty() && (!fitted_ || blocked(path) == 0)) {
        return path;
      }
      failed = path.poses.empty();
      known_ = false;
    }
    const double left = std::hypot(
      used_.x - start.pose.position.x, used_.y - start.pose.position.y);
    if (failed && left <= arrived_) {
      RCLCPP_INFO(logger_, "No plan for the last %.2f m: the path ends here", left);
      path.header = goal.header;
      path.poses = {start};
      return path;
    }
    nav_msgs::msg::Path best;
    GoalPose best_pose = wanted;
    int fewest = 0;
    auto poses = goalPoses(
      wanted, headings_, shift_, [this](const GoalPose & p) {return clearance(p);});
    if (poses.empty()) {
      poses.push_back(wanted);  // The inner planner says why.
    }
    for (const auto & pose : poses) {
      const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - began;
      if (spent.count() > budget_) {
        break;
      }
      path = plan(start, goal, pose);
      if (path.poses.empty()) {
        continue;
      }
      const int hits = blocked(path);
      if (best.poses.empty() || hits < fewest) {
        best = path;
        best_pose = pose;
        fewest = hits;
      }
      if (hits == 0) {
        break;
      }
    }
    if (!best.poses.empty()) {
      used_ = best_pose;
      known_ = planned_ = true;
      fitted_ = fewest == 0;
      RCLCPP_INFO(
        logger_, "Goal at %.0f deg: planned to %.2f m from it at %.0f deg",
        wanted.yaw * 180.0 / M_PI, std::hypot(best_pose.x - wanted.x, best_pose.y - wanted.y),
        best_pose.yaw * 180.0 / M_PI);
      if (!fitted_) {
        RCLCPP_WARN(logger_, "No plan clears the obstacles; the best touches them at %d points", fewest);
      }
      return best;
    }
    if (!error_.empty()) {
      throw std::runtime_error(error_);
    }
    return path;
  }

private:
  // How far (m, to 0.1) the footprint can grow at this pose before it touches
  // an obstacle; negative when the footprint itself does.
  double clearance(const GoalPose & pose)
  {
    auto * costmap = costmap_ros_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
    double room = -1.0;
    for (int k = 0; k <= 5; ++k) {
      auto footprint = costmap_ros_->getRobotFootprint();
      nav2_costmap_2d::padFootprint(footprint, k * 0.02);
      const double cost = checker.footprintCostAtPose(pose.x, pose.y, pose.yaw, footprint);
      if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        break;
      }
      room = k * 0.02;
    }
    return room;
  }

  // Points of the path where the footprint touches an obstacle.
  int blocked(const nav_msgs::msg::Path & path)
  {
    auto * costmap = costmap_ros_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
    const auto footprint = costmap_ros_->getRobotFootprint();
    std::vector<GoalPose> poses;
    for (const auto & entry : path.poses) {
      poses.push_back({entry.pose.position.x, entry.pose.position.y, tf2::getYaw(entry.pose.orientation)});
    }
    return blockedPoses(
      poses, [&](const GoalPose & p) {
        const double cost = checker.footprintCostAtPose(p.x, p.y, p.yaw, footprint);
        return cost < nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::NO_INFORMATION;
      });
  }

  // One pose; an inner planner may report failure by an empty path or by throwing.
  nav_msgs::msg::Path plan(
    const geometry_msgs::msg::PoseStamped & start, geometry_msgs::msg::PoseStamped goal,
    const GoalPose & pose)
  {
    goal.pose.position.x = pose.x;
    goal.pose.position.y = pose.y;
    goal.pose.orientation.x = goal.pose.orientation.y = 0.0;
    goal.pose.orientation.z = std::sin(pose.yaw / 2.0);
    goal.pose.orientation.w = std::cos(pose.yaw / 2.0);
    error_.clear();
    try {
      return inner_->createPlan(start, goal);
    } catch (const std::exception & error) {
      error_ = error.what();
      return nav_msgs::msg::Path();
    }
  }

  // The loader outlives the instance it created (members destroy in reverse).
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_;
  std::shared_ptr<nav2_core::GlobalPlanner> inner_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("AnyPosePlanner")};
  geometry_msgs::msg::PoseStamped goal_;
  std::string error_;
  GoalPose used_{0.0, 0.0, 0.0};
  bool known_{false};
  bool planned_{false};  // this goal had a plan, to used_
  bool fitted_{false};
  double shift_{0.0};
  double arrived_{0.0};
  double budget_{10.0};
  int headings_{36};
};

}  // namespace robot_lab_controller

PLUGINLIB_EXPORT_CLASS(robot_lab_controller::AnyPosePlanner, nav2_core::GlobalPlanner)
