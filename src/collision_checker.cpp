#include "rpp_controller/collision_checker.hpp"

#include <cmath>
#include <stdexcept>

#include "rpp_controller/exceptions.hpp"
#include "rpp_controller/geometry_utils.hpp"

namespace rpp_controller
{

CollisionChecker::CollisionChecker(CostmapInterface * costmap, const ControllerConfig * params)
: costmap_(costmap), params_(params)
{
}

bool CollisionChecker::isCollisionImminent(
  const PoseStamped & robot_pose,
  double linear_vel, double angular_vel,
  double carrot_dist, double dist_to_path_end)
{
  if (inCollision(
      robot_pose.pose.x, robot_pose.pose.y, robot_pose.pose.theta))
  {
    return true;
  }

  double projection_time = 0.0;
  if (std::fabs(linear_vel) < 0.01 && std::fabs(angular_vel) > 0.01) {
    double max_radius = costmap_->getCircumscribedRadius();
    projection_time =
      2.0 * std::sin((costmap_->getResolution() / 2) / max_radius) / std::fabs(angular_vel);
  } else {
    projection_time = costmap_->getResolution() / std::fabs(linear_vel);
  }

  const Point2D robot_xy{robot_pose.pose.x, robot_pose.pose.y};
  Pose2D curr_pose = robot_pose.pose;

  double max_allowed_time_to_collision_check = params_->max_allowed_time_to_collision_up_to_carrot;
  double simulation_distance_limit = carrot_dist;
  if (params_->min_distance_to_obstacle > 0.0) {
    max_allowed_time_to_collision_check = std::max(
      params_->max_allowed_time_to_collision_up_to_carrot,
      params_->min_distance_to_obstacle / std::max(
        std::abs(linear_vel),
        params_->min_approach_linear_velocity)
    );
    if (params_->use_velocity_scaled_lookahead_dist) {
      double base_simulation_dist;
      if (params_->allow_obstacle_checking_beyond_goal) {
        base_simulation_dist = std::max(carrot_dist, params_->min_distance_to_obstacle);
      } else {
        const double effective_min_dist = std::min(
          params_->min_distance_to_obstacle, dist_to_path_end);
        base_simulation_dist = std::max(carrot_dist, effective_min_dist);
      }
      simulation_distance_limit = std::min(base_simulation_dist, params_->max_lookahead_dist);
    }
  }

  int i = 1;
  while (i * projection_time < max_allowed_time_to_collision_check) {
    i++;

    double theta = curr_pose.theta;

    curr_pose.x += projection_time * (linear_vel * std::cos(theta));
    curr_pose.y += projection_time * (linear_vel * std::sin(theta));
    theta += projection_time * angular_vel;
    curr_pose.theta = theta;

    if (std::hypot(curr_pose.x - robot_xy.x,
        curr_pose.y - robot_xy.y) > simulation_distance_limit)
    {
      break;
    }

    if (inCollision(curr_pose.x, curr_pose.y, theta)) {
      return true;
    }
  }

  return false;
}

bool CollisionChecker::inCollision(double x, double y, double theta)
{
  unsigned int mx, my;

  if (!costmap_->worldToMap(x, y, mx, my)) {
    return false;
  }

  double footprint_cost = costmap_->footprintCostAtPose(
    x, y, theta, costmap_->getRobotFootprint());

  if (footprint_cost == static_cast<double>(costmap_values::NO_INFORMATION) &&
    costmap_->isTrackingUnknown())
  {
    return false;
  }

  return footprint_cost >= static_cast<double>(costmap_values::LETHAL_OBSTACLE);
}

double CollisionChecker::costAtPose(double x, double y)
{
  unsigned int mx, my;

  if (!costmap_->worldToMap(x, y, mx, my)) {
    throw ControllerException(
            "CollisionChecker: costmap dimensions too small to encapsulate robot footprint");
  }

  return static_cast<double>(costmap_->getCost(mx, my));
}

}  // namespace rpp_controller
