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

// Poses of ``path`` and midpoints between them where the robot does not fit.
// Those it starts in are not counted: any path away begins there.
inline int blockedPoses(
  const std::vector<GoalPose> & path, const std::function<bool(const GoalPose &)> & fits)
{
  int blocked = 0;
  bool left = false;
  const auto visit = [&](const GoalPose & pose) {
      if (fits(pose)) {
        left = true;
      } else if (left) {
        ++blocked;
      }
    };
  for (size_t i = 0; i < path.size(); ++i) {
    if (i > 0) {
      const auto & a = path[i - 1];
      const auto & b = path[i];
      visit({(a.x + b.x) / 2, (a.y + b.y) / 2, a.yaw + std::remainder(b.yaw - a.yaw, 2.0 * M_PI) / 2});
    }
    visit(path[i]);
  }
  return blocked;
}

}  // namespace robot_lab_controller

#endif  // ROBOT_LAB_CONTROLLER__GOAL_POSES_HPP_
