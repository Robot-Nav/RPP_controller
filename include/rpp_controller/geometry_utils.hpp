#ifndef RPP_CONTROLLER__GEOMETRY_UTILS_HPP_
#define RPP_CONTROLLER__GEOMETRY_UTILS_HPP_

#include <cmath>
#include <vector>
#include "rpp_controller/types.hpp"

namespace rpp_controller
{
namespace geometry_utils
{

inline double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

inline double calculatePathLength(const Path & path)
{
  double length = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    double dx = path.poses[i].pose.x - path.poses[i - 1].pose.x;
    double dy = path.poses[i].pose.y - path.poses[i - 1].pose.y;
    length += std::hypot(dx, dy);
  }
  return length;
}

Path transformPathToRobotFrame(const Path & global_path, const PoseStamped & robot_pose);

PoseStamped getLookAheadPoint(double lookahead_dist, const Path & path, bool interpolate = false);

}  // namespace geometry_utils
}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__GEOMETRY_UTILS_HPP_
