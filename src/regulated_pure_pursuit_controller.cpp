#include "rpp_controller/regulated_pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "rpp_controller/geometry_utils.hpp"

namespace rpp_controller
{

RegulatedPurePursuitController::RegulatedPurePursuitController() = default;

RegulatedPurePursuitController::~RegulatedPurePursuitController() = default;

void RegulatedPurePursuitController::configure(
  const ControllerConfig & config,
  CostmapInterface * costmap,
  double control_frequency)
{
  std::lock_guard<std::mutex> lock(config_mutex_);

  config_ = config;
  base_max_linear_vel_ = config_.max_linear_vel;
  costmap_ = costmap;
  control_duration_ = 1.0 / control_frequency;

  collision_checker_ = std::make_unique<CollisionChecker>(costmap_, &config_);
}

double calculateCurvature(const Pose2D & lookahead_point)
{
  const double carrot_dist2 =
    (lookahead_point.x * lookahead_point.x) +
    (lookahead_point.y * lookahead_point.y);

  if (carrot_dist2 > 0.001) {
    return 2.0 * lookahead_point.y / carrot_dist2;
  }
  return 0.0;
}

double RegulatedPurePursuitController::getLookAheadDistance(const Twist2D & speed) const
{
  double lookahead_dist = config_.lookahead_dist;
  if (config_.use_velocity_scaled_lookahead_dist) {
    lookahead_dist = std::fabs(speed.linear_x) * config_.lookahead_time;
    lookahead_dist = std::clamp(
      lookahead_dist, config_.min_lookahead_dist, config_.max_lookahead_dist);
  }
  return lookahead_dist;
}

bool RegulatedPurePursuitController::shouldRotateToPath(
  const PoseStamped & carrot_pose,
  double & angle_to_path,
  double & x_vel_sign) const
{
  angle_to_path = std::atan2(carrot_pose.pose.y, carrot_pose.pose.x);
  if (x_vel_sign < 0.0) {
    angle_to_path = geometry_utils::normalizeAngle(angle_to_path + M_PI);
  }
  return config_.use_rotate_to_heading &&
         std::fabs(angle_to_path) > config_.rotate_to_heading_min_angle;
}

bool RegulatedPurePursuitController::shouldRotateToGoalHeading(
  GoalCheckerInterface * goal_checker,
  const PoseStamped & robot_pose,
  const PoseStamped & goal_pose,
  const Twist2D & speed,
  const Path & transformed_plan) const
{
  if (!config_.use_rotate_to_heading) {
    return false;
  }
  return goal_checker->isGoalXYReached(
    robot_pose.pose, goal_pose.pose, speed, transformed_plan);
}

void RegulatedPurePursuitController::rotateToHeading(
  double & linear_vel, double & angular_vel,
  double angle_to_path, const Twist2D & curr_speed) const
{
  linear_vel = 0.0;
  const double sign = angle_to_path > 0.0 ? 1.0 : -1.0;
  angular_vel = sign * config_.rotate_to_heading_angular_vel;

  const double dt = control_duration_;
  const double min_feasible = curr_speed.angular_z - config_.max_angular_accel * dt;
  const double max_feasible = curr_speed.angular_z + config_.max_angular_accel * dt;
  angular_vel = std::clamp(angular_vel, min_feasible, max_feasible);

  const double max_vel_to_stop =
    std::sqrt(2.0 * config_.max_angular_accel * std::fabs(angle_to_path));
  if (std::fabs(angular_vel) > max_vel_to_stop) {
    angular_vel = sign * max_vel_to_stop;
  }
}

void RegulatedPurePursuitController::applyConstraints(
  double curvature, const Twist2D & /*curr_speed*/,
  double pose_cost, const Path & path, double & linear_vel, double & sign) const
{
  double curvature_vel = linear_vel;
  double cost_vel = linear_vel;

  if (config_.use_regulated_linear_velocity_scaling) {
    curvature_vel = heuristics::curvatureConstraint(
      linear_vel, curvature, config_.regulated_linear_scaling_min_radius);
  }

  if (config_.use_cost_regulated_linear_velocity_scaling) {
    cost_vel = heuristics::costConstraint(linear_vel, pose_cost, costmap_, &config_);
  }

  linear_vel = std::min(cost_vel, curvature_vel);
  linear_vel = std::max(linear_vel, config_.regulated_linear_scaling_min_speed);

  linear_vel = heuristics::approachVelocityConstraint(
    linear_vel, path, config_.min_approach_linear_velocity,
    config_.approach_velocity_scaling_dist);

  linear_vel = std::clamp(std::fabs(linear_vel), 0.0, config_.max_linear_vel);
  linear_vel = sign * linear_vel;
}

VelocityCommand RegulatedPurePursuitController::computeVelocityCommands(
  const PoseStamped & robot_pose,
  const Twist2D & speed,
  GoalCheckerInterface * goal_checker,
  const Path & global_plan,
  const PoseStamped & global_goal)
{
  std::lock_guard<std::mutex> lock(config_mutex_);

  Path transformed_plan = geometry_utils::transformPathToRobotFrame(
    global_plan, robot_pose);

  if (transformed_plan.poses.empty()) {
    throw ControllerTFError("Unable to transform plan pose into local frame");
  }

  double lookahead_dist = getLookAheadDistance(speed);
  double curv_lookahead_dist = config_.curvature_lookahead_dist;

  PoseStamped carrot_pose = geometry_utils::getLookAheadPoint(lookahead_dist, transformed_plan);
  PoseStamped rotate_to_path_carrot_pose = carrot_pose;

  double linear_vel, angular_vel;

  double lookahead_curvature = calculateCurvature(carrot_pose.pose);

  double regulation_curvature = lookahead_curvature;
  if (config_.use_fixed_curvature_lookahead) {
    PoseStamped curvature_lookahead_pose = geometry_utils::getLookAheadPoint(
      curv_lookahead_dist, transformed_plan, config_.interpolate_curvature_after_goal);
    rotate_to_path_carrot_pose = curvature_lookahead_pose;
    regulation_curvature = calculateCurvature(curvature_lookahead_pose.pose);
  }

  double x_vel_sign = 1.0;
  if (config_.allow_reversing) {
    x_vel_sign = carrot_pose.pose.x >= 0.0 ? 1.0 : -1.0;
  }

  linear_vel = config_.max_linear_vel;

  double angle_to_heading;
  if (shouldRotateToGoalHeading(
      goal_checker, robot_pose, global_goal, speed, global_plan))
  {
    is_rotating_to_heading_ = true;
    double angle_to_goal = transformed_plan.poses.back().pose.theta;
    rotateToHeading(linear_vel, angular_vel, angle_to_goal, speed);
  } else if (shouldRotateToPath(rotate_to_path_carrot_pose, angle_to_heading, x_vel_sign)) {
    is_rotating_to_heading_ = true;
    rotateToHeading(linear_vel, angular_vel, angle_to_heading, speed);
  } else {
    is_rotating_to_heading_ = false;
    applyConstraints(
      regulation_curvature, speed,
      collision_checker_->costAtPose(robot_pose.pose.x, robot_pose.pose.y),
      transformed_plan, linear_vel, x_vel_sign);

    if (cancelling_) {
      const double dt = control_duration_;
      linear_vel = speed.linear_x - x_vel_sign * dt * config_.cancel_deceleration;

      if (x_vel_sign > 0) {
        if (linear_vel <= 0) {
          linear_vel = 0;
          finished_cancelling_ = true;
        }
      } else {
        if (linear_vel >= 0) {
          linear_vel = 0;
          finished_cancelling_ = true;
        }
      }
    }

    if (!config_.use_dynamic_window) {
      angular_vel = linear_vel * regulation_curvature;
    } else {
      const double regulated_linear_vel = linear_vel;
      const Twist2D current_speed = last_command_velocity_;

      std::tie(linear_vel, angular_vel) =
        dynamic_window_pure_pursuit::computeDynamicWindowVelocities(
        current_speed,
        config_.max_linear_vel,
        config_.min_linear_vel,
        config_.max_angular_vel,
        config_.min_angular_vel,
        config_.max_linear_accel,
        config_.max_linear_decel,
        config_.max_angular_accel,
        config_.max_angular_decel,
        regulated_linear_vel,
        regulation_curvature,
        x_vel_sign,
        control_duration_);
    }
  }

  const double dist_to_path_end = geometry_utils::calculatePathLength(transformed_plan);
  const double carrot_dist = std::hypot(carrot_pose.pose.x, carrot_pose.pose.y);
  if (config_.use_collision_detection &&
    collision_checker_->isCollisionImminent(
      robot_pose, linear_vel, angular_vel, carrot_dist, dist_to_path_end))
  {
    throw NoValidControl("RegulatedPurePursuitController detected collision ahead!");
  }

  VelocityCommand cmd_vel;
  cmd_vel.frame_id = robot_pose.frame_id;
  cmd_vel.timestamp = robot_pose.timestamp;
  cmd_vel.linear_x = linear_vel;
  cmd_vel.angular_z = angular_vel;

  last_command_velocity_ = Twist2D{linear_vel, 0.0, angular_vel};

  return cmd_vel;
}

bool RegulatedPurePursuitController::cancel()
{
  if (!config_.use_cancel_deceleration) {
    return true;
  }
  cancelling_ = true;
  return finished_cancelling_;
}

void RegulatedPurePursuitController::reset()
{
  std::lock_guard<std::mutex> lock(config_mutex_);
  cancelling_ = false;
  finished_cancelling_ = false;
  last_command_velocity_ = Twist2D{};
}

void RegulatedPurePursuitController::setSpeedLimit(double speed_limit, bool percentage)
{
  std::lock_guard<std::mutex> lock(config_mutex_);

  if (speed_limit == static_cast<double>(costmap_values::NO_SPEED_LIMIT)) {
    config_.max_linear_vel = base_max_linear_vel_;
  } else {
    if (percentage) {
      config_.max_linear_vel = base_max_linear_vel_ * speed_limit / 100.0;
    } else {
      config_.max_linear_vel = speed_limit;
    }
  }
}

const ControllerConfig & RegulatedPurePursuitController::getConfig() const
{
  return config_;
}

ControllerConfig & RegulatedPurePursuitController::getConfigMutable()
{
  return config_;
}

}  // namespace rpp_controller
