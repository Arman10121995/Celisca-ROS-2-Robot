#ifndef ROBOT_LAB_CONTROLLER__GOAL_HOLD_HPP_
#define ROBOT_LAB_CONTROLLER__GOAL_HOLD_HPP_

#include <cmath>

namespace robot_lab_controller
{

// Decides when a robot that turns to the goal heading also has to step back to
// the goal: once its distance exceeds the XY tolerance, and until it is within
// half of it, so that it does not start again at the edge.
class GoalHold
{
public:
  bool update(double distance, double xy_tolerance)
  {
    if (distance > xy_tolerance) {
      stepping_ = true;
    } else if (distance <= 0.5 * xy_tolerance) {
      stepping_ = false;
    }
    return stepping_;
  }

  void reset() {stepping_ = false;}

private:
  bool stepping_{false};
};

// Regulated Pure Pursuit turns to the goal heading at a constant rate for as
// long as it is asked.  While the robot still steps towards the goal, the turn
// ends within half the heading tolerance instead of swinging through it.
inline double holdTurn(double turn, double heading_error, double yaw_tolerance)
{
  const double error = std::fabs(std::remainder(heading_error, 2.0 * M_PI));
  return error <= 0.5 * yaw_tolerance ? 0.0 : turn;
}

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__GOAL_HOLD_HPP_
