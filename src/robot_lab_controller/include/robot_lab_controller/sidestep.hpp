#ifndef ROBOT_LAB_CONTROLLER__SIDESTEP_HPP_
#define ROBOT_LAB_CONTROLLER__SIDESTEP_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

namespace robot_lab_controller
{

struct SidestepPoint
{
  double x, y;
};

// Body-frame velocity (vx, vy) of ``speed`` straight towards a point, from a
// pose (x, y, yaw) in the same frame as the point.  Zero at the point itself.
inline SidestepPoint sidestepVelocity(
  double x, double y, double yaw, double goal_x, double goal_y, double speed)
{
  const double dx = goal_x - x, dy = goal_y - y;
  const double distance = std::hypot(dx, dy);
  if (distance < 1e-6) {
    return {0.0, 0.0};
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {speed * (c * dx + s * dy) / distance, speed * (-s * dx + c * dy) / distance};
}

// Points at most ``step`` apart on the straight line to the goal, the goal
// included and the start left out: the robot already stands there.
inline std::vector<SidestepPoint> sidestepLine(
  double x, double y, double goal_x, double goal_y, double step)
{
  const double distance = std::hypot(goal_x - x, goal_y - y);
  const int n = std::max(1, static_cast<int>(std::ceil(distance / step)));
  std::vector<SidestepPoint> points;
  for (int i = 1; i <= n; ++i) {
    const double f = static_cast<double>(i) / n;
    points.push_back({x + f * (goal_x - x), y + f * (goal_y - y)});
  }
  return points;
}

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__SIDESTEP_HPP_
