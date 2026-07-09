#include "rpp_controller/dynamic_window_pure_pursuit_functions.hpp"
#include "rpp_controller/types.hpp"
#include <gtest/gtest.h>

using namespace rpp_controller::dynamic_window_pure_pursuit;

TEST(DynamicWindowPurePursuitTest, computeDynamicWindow)
{
  double max_linear_vel = 0.5;
  double min_linear_vel = -0.5;
  double max_angular_vel = 1.0;
  double min_angular_vel = -1.0;
  double max_linear_accel = 0.5;
  double max_linear_decel = -1.0;
  double max_angular_accel = 1.0;
  double max_angular_decel = -2.0;
  double control_duration = 1.0 / 20.0;

  DynamicWindowBounds dw;
  rpp_controller::Twist2D current_speed{};

  current_speed.linear_x = 0.5;
  current_speed.angular_z = 0.2;
  dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel,
    max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel,
    max_angular_accel, max_angular_decel, control_duration);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.5);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.45);
  EXPECT_DOUBLE_EQ(dw.max_angular_vel, 0.25);
  EXPECT_DOUBLE_EQ(dw.min_angular_vel, 0.10);

  current_speed.linear_x = 0.3;
  current_speed.angular_z = -0.2;
  dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel,
    max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel,
    max_angular_accel, max_angular_decel, control_duration);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.325);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.25);
  EXPECT_DOUBLE_EQ(dw.max_angular_vel, -0.1);
  EXPECT_DOUBLE_EQ(dw.min_angular_vel, -0.25);

  current_speed.linear_x = 0.0;
  current_speed.angular_z = 0.0;
  dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel,
    max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel,
    max_angular_accel, max_angular_decel, control_duration);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.025);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.025);
  EXPECT_DOUBLE_EQ(dw.max_angular_vel, 0.05);
  EXPECT_DOUBLE_EQ(dw.min_angular_vel, -0.05);

  current_speed.linear_x = -0.3;
  current_speed.angular_z = 0.2;
  dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel,
    max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel,
    max_angular_accel, max_angular_decel, control_duration);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.25);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.325);
  EXPECT_DOUBLE_EQ(dw.max_angular_vel, 0.25);
  EXPECT_DOUBLE_EQ(dw.min_angular_vel, 0.10);

  current_speed.linear_x = -0.5;
  current_speed.angular_z = -0.2;
  dw = computeDynamicWindow(
    current_speed, max_linear_vel, min_linear_vel,
    max_angular_vel, min_angular_vel,
    max_linear_accel, max_linear_decel,
    max_angular_accel, max_angular_decel, control_duration);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.45);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.5);
  EXPECT_DOUBLE_EQ(dw.max_angular_vel, -0.1);
  EXPECT_DOUBLE_EQ(dw.min_angular_vel, -0.25);
}

TEST(DynamicWindowPurePursuitTest, applyRegulationToDynamicWindow)
{
  double regulated_linear_vel;
  DynamicWindowBounds dw;

  regulated_linear_vel = 0.3;
  dw.max_linear_vel = 0.5;
  dw.min_linear_vel = 0.4;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.4);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.4);

  dw.max_linear_vel = 0.4;
  dw.min_linear_vel = 0.2;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.2);

  dw.max_linear_vel = 0.2;
  dw.min_linear_vel = 0.1;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.2);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.1);

  dw.max_linear_vel = 0.1;
  dw.min_linear_vel = -0.2;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.0);

  dw.max_linear_vel = -0.1;
  dw.min_linear_vel = -0.3;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.1);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.1);

  regulated_linear_vel = -0.3;
  dw.max_linear_vel = 0.3;
  dw.min_linear_vel = 0.1;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, 0.1);

  dw.max_linear_vel = 0.1;
  dw.min_linear_vel = -0.2;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, 0.0);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.2);

  dw.max_linear_vel = -0.2;
  dw.min_linear_vel = -0.3;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.2);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.3);

  dw.max_linear_vel = -0.2;
  dw.min_linear_vel = -0.4;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.2);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.3);

  dw.max_linear_vel = -0.4;
  dw.min_linear_vel = -0.5;
  applyRegulationToDynamicWindow(regulated_linear_vel, dw);
  EXPECT_DOUBLE_EQ(dw.max_linear_vel, -0.4);
  EXPECT_DOUBLE_EQ(dw.min_linear_vel, -0.4);
}

TEST(DynamicWindowPurePursuitTest, computeOptimalVelocityWithinDynamicWindow)
{
  DynamicWindowBounds dw;
  double optimal_linear_vel;
  double optimal_angular_vel;

  double sign = 1.0;
  double curvature = 0.0;

  dw.max_linear_vel = 0.3;
  dw.min_linear_vel = 0.1;
  dw.max_angular_vel = 0.1;
  dw.min_angular_vel = -0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.0);

  dw.max_linear_vel = 0.3;
  dw.min_linear_vel = 0.1;
  dw.max_angular_vel = 0.3;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.1);

  curvature = 1.0;
  dw.max_linear_vel = 0.2;
  dw.min_linear_vel = 0.0;
  dw.max_angular_vel = 0.3;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.2);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.2);

  dw.max_linear_vel = 0.4;
  dw.min_linear_vel = 0.3;
  dw.max_angular_vel = 0.2;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.2);

  sign = -1.0;
  curvature = 0.0;
  dw.max_linear_vel = 0.3;
  dw.min_linear_vel = 0.1;
  dw.max_angular_vel = 0.1;
  dw.min_angular_vel = -0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.0);

  dw.max_linear_vel = 0.3;
  dw.min_linear_vel = 0.1;
  dw.max_angular_vel = 0.3;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.1);

  curvature = 1.0;
  dw.max_linear_vel = 0.2;
  dw.min_linear_vel = 0.0;
  dw.max_angular_vel = 0.3;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.1);

  dw.max_linear_vel = 0.4;
  dw.min_linear_vel = 0.3;
  dw.max_angular_vel = 0.2;
  dw.min_angular_vel = 0.1;
  std::tie(optimal_linear_vel, optimal_angular_vel) =
    computeOptimalVelocityWithinDynamicWindow(dw, curvature, sign);
  EXPECT_DOUBLE_EQ(optimal_linear_vel, 0.3);
  EXPECT_DOUBLE_EQ(optimal_angular_vel, 0.2);
}
