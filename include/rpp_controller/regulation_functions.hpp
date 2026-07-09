#ifndef RPP_CONTROLLER__REGULATION_FUNCTIONS_HPP_
#define RPP_CONTROLLER__REGULATION_FUNCTIONS_HPP_

#include <algorithm>
#include <cmath>

#include "rpp_controller/controller_config.hpp"
#include "rpp_controller/costmap_interface.hpp"
#include "rpp_controller/geometry_utils.hpp"
#include "rpp_controller/types.hpp"

namespace rpp_controller
{
namespace heuristics
{

inline double curvatureConstraint(
  double raw_linear_vel, double curvature, double min_radius)
{
  const double radius = std::fabs(1.0 / curvature);
  if (radius < min_radius) {
    return raw_linear_vel * (1.0 - (std::fabs(radius - min_radius) / min_radius));
  }
  return raw_linear_vel;
}

inline double costConstraint(
  double raw_linear_vel,
  double pose_cost,
  const CostmapInterface * costmap,
  const ControllerConfig * params)
{
  if (pose_cost != static_cast<double>(costmap_values::NO_INFORMATION) &&
    pose_cost != static_cast<double>(costmap_values::FREE_SPACE))
  {
    const double inscribed_radius = costmap->getInscribedRadius();

    const double min_distance_to_obstacle =
      (params->inflation_cost_scaling_factor * inscribed_radius -
       std::log(pose_cost) + std::log(253.0)) /
      params->inflation_cost_scaling_factor;

    if (min_distance_to_obstacle < params->cost_scaling_dist) {
      return raw_linear_vel *
             (params->cost_scaling_gain * min_distance_to_obstacle /
              params->cost_scaling_dist);
    }
  }

  return raw_linear_vel;
}

inline double approachVelocityScalingFactor(
  const Path & transformed_path,
  double approach_velocity_scaling_dist)
{
  const double remaining_distance = geometry_utils::calculatePathLength(transformed_path);
  if (remaining_distance < approach_velocity_scaling_dist) {
    const auto & last = transformed_path.poses.back().pose;
    return std::hypot(last.x, last.y) / approach_velocity_scaling_dist;
  }
  return 1.0;
}

inline double approachVelocityConstraint(
  double constrained_linear_vel,
  const Path & path,
  double min_approach_velocity,
  double approach_velocity_scaling_dist)
{
  double velocity_scaling = approachVelocityScalingFactor(path, approach_velocity_scaling_dist);
  double approach_vel = constrained_linear_vel * velocity_scaling;

  if (approach_vel < min_approach_velocity) {
    approach_vel = min_approach_velocity;
  }

  return std::min(constrained_linear_vel, approach_vel);
}

}  // namespace heuristics
}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__REGULATION_FUNCTIONS_HPP_
