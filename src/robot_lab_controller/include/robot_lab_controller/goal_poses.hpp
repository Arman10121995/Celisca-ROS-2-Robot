#ifndef ROBOT_LAB_CONTROLLER__GOAL_POSES_HPP_
#define ROBOT_LAB_CONTROLLER__GOAL_POSES_HPP_

#include <algorithm>
#include <cmath>
#include <functional>
#include <tuple>
#include <vector>

namespace robot_lab_controller
{

struct GoalPose
{
  double x, y, yaw;
};

// Poses that stand in for ``wanted``: ``headings`` evenly spaced headings at
// the goal and at eight points on circles of 0.05 m steps up to ``shift``.
// ``clearance`` (m, negative: the robot does not fit) ranks them, the roomiest
// first; equal ones by the smaller shift, then the nearer heading.
inline std::vector<GoalPose> goalPoses(
  const GoalPose & wanted, int headings, double shift,
  const std::function<double(const GoalPose &)> & clearance)
{
  using Ranked = std::tuple<double, double, double, GoalPose>;
  std::vector<Ranked> ranked;
  const double step = 2.0 * M_PI / headings;
  for (int ring = 0; ring * 0.05 <= shift + 1e-9; ++ring) {
    const double radius = ring * 0.05;
    for (int side = 0; side < (ring ? 8 : 1); ++side) {
      for (int k = 0; k < headings; ++k) {
        const GoalPose pose{
          wanted.x + radius * std::cos(side * M_PI / 4), wanted.y + radius * std::sin(side * M_PI / 4),
          wanted.yaw + k * step};
        const double room = clearance(pose);
        if (room >= 0.0) {
          ranked.emplace_back(-room, radius, std::min(k, headings - k) * step, pose);
        }
      }
    }
  }
  std::stable_sort(
    ranked.begin(), ranked.end(), [](const Ranked & a, const Ranked & b) {
      return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
             std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
  std::vector<GoalPose> poses;
  for (const auto & entry : ranked) {
    poses.push_back(std::get<3>(entry));
  }
  return poses;
}

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__GOAL_POSES_HPP_
