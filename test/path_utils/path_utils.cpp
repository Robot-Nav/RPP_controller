#include "path_utils.hpp"

#include <cmath>

#include "rpp_controller/geometry_utils.hpp"

namespace path_utils
{

using rpp_controller::Pose2D;
using rpp_controller::PoseStamped;
using rpp_controller::Path;

static void append_transform_to_path(Path & path, double dx, double dy, double dtheta)
{
  if (path.poses.empty()) {
    PoseStamped ps;
    ps.pose = Pose2D{0.0, 0.0, 0.0};
    path.poses.push_back(ps);
  }

  const Pose2D & prev = path.poses.back().pose;
  const double cos_t = std::cos(prev.theta);
  const double sin_t = std::sin(prev.theta);

  PoseStamped new_ps;
  new_ps.pose.x = prev.x + dx * cos_t - dy * sin_t;
  new_ps.pose.y = prev.y + dx * sin_t + dy * cos_t;
  new_ps.pose.theta = rpp_controller::geometry_utils::normalizeAngle(prev.theta + dtheta);
  path.poses.push_back(new_ps);
}

void Straight::append(Path & path, double spacing) const
{
  auto num_points = static_cast<size_t>(std::floor(length_ / spacing));
  path.poses.reserve(path.poses.size() + num_points);
  for (size_t i = 1; i <= num_points; ++i) {
    append_transform_to_path(path, spacing, 0.0, 0.0);
  }
}

static double chord_length(double radius, double radians)
{
  return 2.0 * radius * std::sin(radians / 2.0);
}

void Arc::append(Path & path, double spacing) const
{
  double length = radius_ * std::fabs(radians_);
  size_t num_points = static_cast<size_t>(std::floor(length / spacing));
  if (num_points == 0) {
    num_points = 1;
  }
  double radians_per_step = radians_ / static_cast<double>(num_points);
  double chord = chord_length(radius_, std::fabs(radians_per_step));
  path.poses.reserve(path.poses.size() + num_points);
  for (size_t i = 0; i < num_points; ++i) {
    append_transform_to_path(path, chord, 0.0, radians_per_step);
  }
}

Path generate_path(
  const PoseStamped & start,
  double spacing,
  std::initializer_list<std::unique_ptr<PathSegment>> segments)
{
  Path path;
  path.poses.push_back(start);
  for (const auto & segment : segments) {
    segment->append(path, spacing);
  }
  return path;
}

}  // namespace path_utils
