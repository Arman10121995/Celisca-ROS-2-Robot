#ifndef ROBOT_LAB_CONTROLLER__GOAL_LATCH_HPP_
#define ROBOT_LAB_CONTROLLER__GOAL_LATCH_HPP_

#include <cmath>

namespace robot_lab_controller
{

// Remembers that the robot reached a goal's position, as Nav2's stateful
// goal checker does, so that Regulated Pure Pursuit keeps turning to the
// goal heading when the estimate wobbles back out of the XY tolerance.
// Released by a new goal, or when the robot is clearly away from this one
// (beyond the tolerance plus ``release``).
class GoalLatch
{
public:
  explicit GoalLatch(double release = 0.15)
  : release_(release) {}

  // A plan's final pose; a different goal releases the latch.
  void setGoal(double x, double y, double yaw)
  {
    const double turn = std::remainder(yaw - yaw_, 2.0 * M_PI);
    // The 1 Hz replans of one goal end within a few centimetres of it.
    if (!has_goal_ || std::hypot(x - x_, y - y_) > 0.05 || std::fabs(turn) > 0.05) {
      latched_ = false;
    }
    x_ = x;
    y_ = y;
    yaw_ = yaw;
    has_goal_ = true;
  }

  // The robot's distance to the goal against the checker's XY tolerance;
  // returns the tolerance RPP should use.
  double update(double distance, double xy_tolerance)
  {
    if (distance <= xy_tolerance) {
      latched_ = true;
    } else if (distance > xy_tolerance + release_) {
      latched_ = false;
    }
    return latched_ ? xy_tolerance + release_ : xy_tolerance;
  }

  void reset()
  {
    latched_ = false;
    has_goal_ = false;
  }

  bool latched() const {return latched_;}

private:
  double release_;
  double x_{0.0}, y_{0.0}, yaw_{0.0};
  bool has_goal_{false};
  bool latched_{false};
};

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__GOAL_LATCH_HPP_
