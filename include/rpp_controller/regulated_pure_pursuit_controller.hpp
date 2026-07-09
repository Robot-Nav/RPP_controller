#ifndef RPP_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_
#define RPP_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "rpp_controller/collision_checker.hpp"
#include "rpp_controller/controller_config.hpp"
#include "rpp_controller/costmap_interface.hpp"
#include "rpp_controller/exceptions.hpp"
#include "rpp_controller/goal_checker_interface.hpp"
#include "rpp_controller/regulation_functions.hpp"
#include "rpp_controller/dynamic_window_pure_pursuit_functions.hpp"
#include "rpp_controller/types.hpp"

namespace rpp_controller
{

class RegulatedPurePursuitController
{
public:
  RegulatedPurePursuitController();
  ~RegulatedPurePursuitController();

  void configure(
    const ControllerConfig & config,
    CostmapInterface * costmap,
    double control_frequency = 20.0);

  VelocityCommand computeVelocityCommands(
    const PoseStamped & robot_pose,
    const Twist2D & current_velocity,
    GoalCheckerInterface * goal_checker,
    const Path & global_plan,
    const PoseStamped & global_goal);

  bool cancel();
  void reset();
  void setSpeedLimit(double speed_limit, bool percentage);

  const ControllerConfig & getConfig() const;
  ControllerConfig & getConfigMutable();

  double getLookAheadDistance(const Twist2D & speed) const;

  bool shouldRotateToPath(
    const PoseStamped & carrot_pose,
    double & angle_to_path,
    double & x_vel_sign) const;

  bool shouldRotateToGoalHeading(
    GoalCheckerInterface * goal_checker,
    const PoseStamped & robot_pose,
    const PoseStamped & goal_pose,
    const Twist2D & speed,
    const Path & transformed_plan) const;

  void rotateToHeading(
    double & linear_vel, double & angular_vel,
    double angle_to_path, const Twist2D & curr_speed) const;

  void applyConstraints(
    double curvature, const Twist2D & curr_speed,
    double pose_cost, const Path & path,
    double & linear_vel, double & sign) const;

private:
  CostmapInterface * costmap_{nullptr};
  ControllerConfig config_;
  double base_max_linear_vel_{0.0};
  double control_duration_{0.05};
  bool cancelling_{false};
  bool finished_cancelling_{false};
  bool is_rotating_to_heading_{false};
  Twist2D last_command_velocity_;

  std::unique_ptr<CollisionChecker> collision_checker_;
  std::mutex config_mutex_;
};

double calculateCurvature(const Pose2D & lookahead_point);

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_
