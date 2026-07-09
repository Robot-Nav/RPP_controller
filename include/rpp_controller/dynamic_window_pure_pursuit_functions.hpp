#ifndef RPP_CONTROLLER__DYNAMIC_WINDOW_PURE_PURSUIT_FUNCTIONS_HPP_
#define RPP_CONTROLLER__DYNAMIC_WINDOW_PURE_PURSUIT_FUNCTIONS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>

#include "rpp_controller/types.hpp"

namespace rpp_controller
{
namespace dynamic_window_pure_pursuit
{

struct DynamicWindowBounds
{
  double max_linear_vel;
  double min_linear_vel;
  double max_angular_vel;
  double min_angular_vel;
};

inline DynamicWindowBounds computeDynamicWindow(
  const Twist2D & current_speed,
  double max_linear_vel,
  double min_linear_vel,
  double max_angular_vel,
  double min_angular_vel,
  double max_linear_accel,
  double max_linear_decel,
  double max_angular_accel,
  double max_angular_decel,
  double dt)
{
  DynamicWindowBounds dw;
  constexpr double Eps = 1e-3;

  auto compute_window = [&](double current_vel, double v_max, double v_min,
    double a_max, double a_min) {
    double candidate_max = 0.0;
    double candidate_min = 0.0;

    if (current_vel > Eps) {
      candidate_max = current_vel + a_max * dt;
      candidate_min = current_vel + a_min * dt;
    } else if (current_vel < -Eps) {
      candidate_max = current_vel - a_min * dt;
      candidate_min = current_vel - a_max * dt;
    } else {
      candidate_max = current_vel + a_max * dt;
      candidate_min = current_vel - a_max * dt;
    }

    double dw_max = std::min(candidate_max, v_max);
    double dw_min = std::max(candidate_min, v_min);
    return std::make_tuple(dw_max, dw_min);
  };

  std::tie(dw.max_linear_vel, dw.min_linear_vel) =
    compute_window(current_speed.linear_x, max_linear_vel, min_linear_vel,
    max_linear_accel, max_linear_decel);

  std::tie(dw.max_angular_vel, dw.min_angular_vel) =
    compute_window(current_speed.angular_z, max_angular_vel, min_angular_vel,
    max_angular_accel, max_angular_decel);

  return dw;
}

inline void applyRegulationToDynamicWindow(
  double regulated_linear_vel,
  DynamicWindowBounds & dw)
{
  double v_reg_min = std::min(0.0, regulated_linear_vel);
  double v_reg_max = std::max(0.0, regulated_linear_vel);

  dw.min_linear_vel = std::max(dw.min_linear_vel, v_reg_min);
  dw.max_linear_vel = std::min(dw.max_linear_vel, v_reg_max);

  if (dw.min_linear_vel > dw.max_linear_vel) {
    if (dw.min_linear_vel > v_reg_max) {
      dw.max_linear_vel = dw.min_linear_vel;
    } else {
      dw.min_linear_vel = dw.max_linear_vel;
    }
  }
}

inline std::tuple<double, double> computeOptimalVelocityWithinDynamicWindow(
  const DynamicWindowBounds & dw,
  double curvature,
  double sign)
{
  double optimal_linear_vel;
  double optimal_angular_vel;

  if (std::abs(curvature) < 1e-3) {
    if (sign >= 0.0) {
      optimal_linear_vel = dw.max_linear_vel;
    } else {
      optimal_linear_vel = dw.min_linear_vel;
    }

    if (dw.min_angular_vel <= 0.0 && 0.0 <= dw.max_angular_vel) {
      optimal_angular_vel = 0.0;
    } else {
      if (std::abs(dw.min_angular_vel) <= std::abs(dw.max_angular_vel)) {
        optimal_angular_vel = dw.min_angular_vel;
      } else {
        optimal_angular_vel = dw.max_angular_vel;
      }
    }
    return std::make_tuple(optimal_linear_vel, optimal_angular_vel);
  }

  std::pair<double, double> candidates[] = {
    {dw.min_linear_vel, curvature * dw.min_linear_vel},
    {dw.max_linear_vel, curvature * dw.max_linear_vel},
    {dw.min_angular_vel / curvature, dw.min_angular_vel},
    {dw.max_angular_vel / curvature, dw.max_angular_vel}
  };

  double best_linear_vel = -std::numeric_limits<double>::max() * sign;
  double best_angular_vel = 0.0;

  for (auto [linear_vel, angular_vel] : candidates) {
    if (linear_vel >= dw.min_linear_vel &&
      linear_vel <= dw.max_linear_vel &&
      angular_vel >= dw.min_angular_vel &&
      angular_vel <= dw.max_angular_vel)
    {
      if (linear_vel * sign > best_linear_vel * sign) {
        best_linear_vel = linear_vel;
        best_angular_vel = angular_vel;
      }
    }
  }

  if (best_linear_vel != -std::numeric_limits<double>::max() * sign) {
    return std::make_tuple(best_linear_vel, best_angular_vel);
  }

  const std::array<std::array<double, 2>, 4> corners = {{
    {dw.min_linear_vel, dw.min_angular_vel},
    {dw.min_linear_vel, dw.max_angular_vel},
    {dw.max_linear_vel, dw.min_angular_vel},
    {dw.max_linear_vel, dw.max_angular_vel}
  }};

  const double denom = std::sqrt(curvature * curvature + 1.0);
  auto compute_dist = [&](const std::array<double, 2> & corner) -> double {
      return std::abs(curvature * corner[0] - corner[1]) / denom;
    };

  double closest_dist = std::numeric_limits<double>::max();
  best_linear_vel = -std::numeric_limits<double>::max() * sign;
  best_angular_vel = 0.0;

  for (const auto & corner : corners) {
    const double dist = compute_dist(corner);
    if (dist < closest_dist ||
      (std::abs(dist - closest_dist) <= 1e-3 && corner[0] * sign > best_linear_vel * sign))
    {
      closest_dist = dist;
      best_linear_vel = corner[0];
      best_angular_vel = corner[1];
    }
  }

  optimal_linear_vel = best_linear_vel;
  optimal_angular_vel = best_angular_vel;

  return std::make_tuple(optimal_linear_vel, optimal_angular_vel);
}

inline std::tuple<double, double> computeDynamicWindowVelocities(
  const Twist2D & current_speed,
  double max_linear_vel,
  double min_linear_vel,
  double max_angular_vel,
  double min_angular_vel,
  double max_linear_accel,
  double max_linear_decel,
  double max_angular_accel,
  double max_angular_decel,
  double regulated_linear_vel,
  double curvature,
  double sign,
  double dt)
{
  DynamicWindowBounds dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel, max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel, max_angular_accel, max_angular_decel, dt);

  applyRegulationToDynamicWindow(regulated_linear_vel, dw);

  auto [linear_vel, angular_vel] = computeOptimalVelocityWithinDynamicWindow(
    dw, curvature, sign);

  return std::make_tuple(linear_vel, angular_vel);
}

}  // namespace dynamic_window_pure_pursuit
}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__DYNAMIC_WINDOW_PURE_PURSUIT_FUNCTIONS_HPP_
