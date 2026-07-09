#include "rpp_controller/geometry_utils.hpp"

#include <limits>
#include <stdexcept>

namespace rpp_controller
{
namespace geometry_utils
{

Path transformPathToRobotFrame(const Path & global_path, const PoseStamped & robot_pose)
{
  Path transformed;
  transformed.frame_id = robot_pose.frame_id;

  if (global_path.poses.empty()) {
    return transformed;
  }

  size_t closest_idx = 0;
  double min_dist2 = std::numeric_limits<double>::max();
  for (size_t i = 0; i < global_path.poses.size(); ++i) {
    const double dx = global_path.poses[i].pose.x - robot_pose.pose.x;
    const double dy = global_path.poses[i].pose.y - robot_pose.pose.y;
    const double dist2 = dx * dx + dy * dy;
    if (dist2 < min_dist2) {
      min_dist2 = dist2;
      closest_idx = i;
    }
  }

  transformed.poses.reserve(global_path.poses.size() - closest_idx);

  const double cos_theta = std::cos(-robot_pose.pose.theta);
  const double sin_theta = std::sin(-robot_pose.pose.theta);

  for (size_t i = closest_idx; i < global_path.poses.size(); ++i) {
    const auto & pose_stamped = global_path.poses[i];
    const double dx = pose_stamped.pose.x - robot_pose.pose.x;
    const double dy = pose_stamped.pose.y - robot_pose.pose.y;

    PoseStamped transformed_pose;
    transformed_pose.pose.x = dx * cos_theta - dy * sin_theta;
    transformed_pose.pose.y = dx * sin_theta + dy * cos_theta;
    transformed_pose.pose.theta = normalizeAngle(pose_stamped.pose.theta - robot_pose.pose.theta);
    transformed_pose.frame_id = pose_stamped.frame_id;
    transformed_pose.timestamp = pose_stamped.timestamp;
    transformed.poses.push_back(transformed_pose);
  }

  return transformed;
}

PoseStamped getLookAheadPoint(double lookahead_dist, const Path & path, bool interpolate)
{
  PoseStamped default_point;

  if (path.poses.empty()) {
    return default_point;
  }

  if (path.poses.size() == 1) {
    return path.poses[0];
  }

  const double lookahead_dist2 = lookahead_dist * lookahead_dist;

  for (size_t i = 0; i < path.poses.size() - 1; ++i) {
    const Pose2D & p1 = path.poses[i].pose;
    const Pose2D & p2 = path.poses[i + 1].pose;

    const double p2_dist2 = p2.x * p2.x + p2.y * p2.y;

    if (p2_dist2 < lookahead_dist2) {
      continue;
    }

    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    const double a = dx * dx + dy * dy;

    if (a < 1e-9) {
      return path.poses[i + 1];
    }

    const double b = 2.0 * (p1.x * dx + p1.y * dy);
    const double c = p1.x * p1.x + p1.y * p1.y - lookahead_dist2;
    const double discriminant = b * b - 4.0 * a * c;

    if (discriminant >= 0.0) {
      const double sqrt_disc = std::sqrt(discriminant);
      const double t1 = (-b + sqrt_disc) / (2.0 * a);
      const double t2 = (-b - sqrt_disc) / (2.0 * a);

      double t = -1.0;
      if (t1 >= 0.0 && t1 <= 1.0) {
        t = std::max(t, t1);
      }
      if (t2 >= 0.0 && t2 <= 1.0) {
        t = std::max(t, t2);
      }

      if (t >= 0.0) {
        PoseStamped result;
        result.pose.x = p1.x + t * dx;
        result.pose.y = p1.y + t * dy;
        result.pose.theta = p1.theta + t * normalizeAngle(p2.theta - p1.theta);
        result.frame_id = path.poses[i].frame_id;
        result.timestamp = path.poses[i].timestamp;
        return result;
      }
    }

    return path.poses[i + 1];
  }

  if (interpolate && path.poses.size() >= 2) {
    const Pose2D & last = path.poses.back().pose;
    const Pose2D & prev = path.poses[path.poses.size() - 2].pose;
    const double dx = last.x - prev.x;
    const double dy = last.y - prev.y;
    const double seg_len = std::hypot(dx, dy);

    if (seg_len > 1e-9) {
      const double ux = dx / seg_len;
      const double uy = dy / seg_len;
      const double last_dist = std::hypot(last.x, last.y);
      const double extend = lookahead_dist - last_dist;

      if (extend > 0.0) {
        PoseStamped result;
        result.pose.x = last.x + ux * extend;
        result.pose.y = last.y + uy * extend;
        result.pose.theta = last.theta;
        result.frame_id = path.poses.back().frame_id;
        result.timestamp = path.poses.back().timestamp;
        return result;
      }
    }
  }

  return path.poses.back();
}

}  // namespace geometry_utils
}  // namespace rpp_controller
