#ifndef ROBOT_LAB_CONTROLLER__CLOSEST_APPROACH_HPP_
#define ROBOT_LAB_CONTROLLER__CLOSEST_APPROACH_HPP_

#include <algorithm>
#include <cmath>

namespace robot_lab_controller
{

// Decides when a robot that cannot turn on the spot has come as near to a
// position goal as this pass will bring it.  Reached only counts within the
// tolerance, and then when the robot is ``close`` to the goal, is moving
// away from it again by ``rise``, or has come no nearer for ``patience``
// seconds.  An approach broken off there, by a blocked last stretch for
// instance, is done too: it is not walked again.
class ClosestApproach
{
public:
  ClosestApproach(double close = 0.05, double rise = 0.01, double patience = 1.0)
  : close_(close), rise_(rise), patience_(patience) {}

  // The robot's and the goal's position in one frame, and the time in seconds.
  bool update(
    double x, double y, double goal_x, double goal_y, double tolerance, double now)
  {
    const double distance = std::hypot(goal_x - x, goal_y - y);
    if (now - asked_ > patience_ && arriving_) {
      arriving_ = false;
      // Given up earlier.  The same goal again, and still within the tolerance
      // of it, needs no second approach.
      if (std::hypot(goal_x - goal_x_, goal_y - goal_y_) <= 2.0 * tolerance &&
        std::min(distance, std::hypot(goal_x_ - x, goal_y_ - y)) <= tolerance)
      {
        asked_ = now;
        return true;
      }
    }
    asked_ = now;
    if (arriving_) {
      // The 1 Hz replans may end the path elsewhere near the goal.  The robot
      // was already within the tolerance of the last end, so it does not set
      // out for a new one; a goal farther off is another goal.
      const double moved = std::hypot(goal_x - goal_x_, goal_y - goal_y_);
      if (moved > 2.0 * tolerance) {
        arriving_ = false;
      } else if (moved > close_) {
        return finish();
      }
    }
    if (!arriving_) {
      if (distance > tolerance) {
        return false;
      }
      arriving_ = true;
      goal_x_ = goal_x;
      goal_y_ = goal_y;
      nearest_ = distance;
      improved_ = now;
    }
    if (distance < nearest_ - 1e-3) {
      nearest_ = distance;
      improved_ = now;
    }
    if (distance <= close_ || distance > nearest_ + rise_ || now - improved_ > patience_) {
      return finish();
    }
    return false;
  }

  bool arriving() const {return arriving_;}

  void reset() {arriving_ = false;}

private:
  bool finish()
  {
    arriving_ = false;
    return true;
  }

  double close_, rise_, patience_;
  double goal_x_{0.0}, goal_y_{0.0}, nearest_{0.0}, improved_{0.0}, asked_{0.0};
  bool arriving_{false};
};

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__CLOSEST_APPROACH_HPP_
