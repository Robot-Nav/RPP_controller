#ifndef RPP_CONTROLLER__CONTROLLER_CONFIG_HPP_
#define RPP_CONTROLLER__CONTROLLER_CONFIG_HPP_

#include <cmath>
#include <string>

namespace rpp_controller
{

struct ControllerConfig
{
  double max_linear_vel{0.5};
  double min_linear_vel{-0.5};
  double max_angular_vel{2.5};
  double min_angular_vel{-2.5};
  double max_linear_accel{2.5};
  double max_linear_decel{-2.5};
  double max_angular_accel{3.2};
  double max_angular_decel{-3.2};

  double lookahead_dist{0.6};
  double min_lookahead_dist{0.3};
  double max_lookahead_dist{0.9};
  double lookahead_time{1.5};
  bool use_velocity_scaled_lookahead_dist{false};

  double rotate_to_heading_angular_vel{1.8};
  bool use_rotate_to_heading{true};
  double rotate_to_heading_min_angle{0.785};

  double min_approach_linear_velocity{0.05};
  double approach_velocity_scaling_dist{0.6};

  bool use_collision_detection{true};
  double max_allowed_time_to_collision_up_to_carrot{1.0};
  double min_distance_to_obstacle{-1.0};
  bool allow_obstacle_checking_beyond_goal{false};

  bool use_regulated_linear_velocity_scaling{true};
  bool use_cost_regulated_linear_velocity_scaling{true};
  double cost_scaling_dist{0.6};
  double cost_scaling_gain{1.0};
  double inflation_cost_scaling_factor{3.0};
  double regulated_linear_scaling_min_radius{0.9};
  double regulated_linear_scaling_min_speed{0.25};

  bool use_fixed_curvature_lookahead{false};
  double curvature_lookahead_dist{0.6};
  bool interpolate_curvature_after_goal{false};

  bool use_cancel_deceleration{false};
  double cancel_deceleration{3.2};
  bool allow_reversing{false};

  bool use_dynamic_window{false};
};

inline bool validateConfig(const ControllerConfig & config, std::string & error_msg)
{
  if (config.max_linear_vel <= 0.0) {
    error_msg = "max_linear_vel must be positive";
    return false;
  }
  if (config.inflation_cost_scaling_factor <= 0.0) {
    error_msg = "inflation_cost_scaling_factor must be positive";
    return false;
  }
  if (config.lookahead_dist <= 0.0) {
    error_msg = "lookahead_dist must be positive";
    return false;
  }
  if (config.min_lookahead_dist < 0.0 || config.max_lookahead_dist < 0.0) {
    error_msg = "lookahead distance thresholds must be non-negative";
    return false;
  }
  if (config.min_lookahead_dist > config.max_lookahead_dist) {
    error_msg = "min_lookahead_dist must be <= max_lookahead_dist";
    return false;
  }
  if (config.use_rotate_to_heading && config.allow_reversing) {
    error_msg = "use_rotate_to_heading and allow_reversing cannot both be true";
    return false;
  }
  if (config.interpolate_curvature_after_goal && !config.use_fixed_curvature_lookahead) {
    error_msg = "interpolate_curvature_after_goal requires use_fixed_curvature_lookahead";
    return false;
  }
  return true;
}

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__CONTROLLER_CONFIG_HPP_
