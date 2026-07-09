#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "rpp_controller/regulated_pure_pursuit_controller.hpp"
#include "rpp_controller/simple_costmap.hpp"
#include "rpp_controller/goal_checker_interface.hpp"
#include "path_utils/path_utils.hpp"

using namespace rpp_controller;

class RegulatedPurePursuitTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    costmap_ = std::make_unique<SimpleCostmap>(
      20.0, 20.0, 0.05, 0.15, 0.25, "map", "base_link");

    config_.max_linear_vel = 0.5;
    config_.min_linear_vel = -0.5;
    config_.max_angular_vel = 2.5;
    config_.min_angular_vel = -2.5;
    config_.lookahead_dist = 0.6;
    config_.use_collision_detection = false;
    config_.use_regulated_linear_velocity_scaling = true;
    config_.use_cost_regulated_linear_velocity_scaling = false;
    config_.use_rotate_to_heading = false;
    config_.regulated_linear_scaling_min_radius = 0.9;
    config_.regulated_linear_scaling_min_speed = 0.25;
    config_.approach_velocity_scaling_dist = 0.6;
    config_.min_approach_linear_velocity = 0.05;

    controller_ = std::make_unique<RegulatedPurePursuitController>();
    controller_->configure(config_, costmap_.get(), 20.0);

    goal_checker_ = std::make_unique<SimpleGoalChecker>(0.25);
  }

  ControllerConfig config_;
  std::unique_ptr<SimpleCostmap> costmap_;
  std::unique_ptr<RegulatedPurePursuitController> controller_;
  std::unique_ptr<GoalCheckerInterface> goal_checker_;
};

TEST_F(RegulatedPurePursuitTest, lookaheadDistanceStatic)
{
  Twist2D speed{0.5, 0.0, 0.0};
  double dist = controller_->getLookAheadDistance(speed);
  EXPECT_NEAR(dist, config_.lookahead_dist, 1e-9);
}

TEST_F(RegulatedPurePursuitTest, lookaheadDistanceVelocityScaled)
{
  config_.use_velocity_scaled_lookahead_dist = true;
  config_.lookahead_time = 1.5;
  config_.min_lookahead_dist = 0.3;
  config_.max_lookahead_dist = 0.9;
  controller_->configure(config_, costmap_.get(), 20.0);

  Twist2D speed{0.5, 0.0, 0.0};
  double dist = controller_->getLookAheadDistance(speed);
  EXPECT_NEAR(dist, 0.75, 1e-9);

  speed.linear_x = 1.0;
  dist = controller_->getLookAheadDistance(speed);
  EXPECT_NEAR(dist, 0.9, 1e-9);

  speed.linear_x = 0.1;
  dist = controller_->getLookAheadDistance(speed);
  EXPECT_NEAR(dist, 0.3, 1e-9);
}

TEST_F(RegulatedPurePursuitTest, computeVelocityStraightLine)
{
  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path plan = path_utils::generate_path(robot_pose, 0.05, {
    std::make_unique<path_utils::Straight>(5.0)
  });

  PoseStamped goal = plan.poses.back();
  Twist2D speed{0.0, 0.0, 0.0};

  VelocityCommand cmd = controller_->computeVelocityCommands(
    robot_pose, speed, goal_checker_.get(), plan, goal);

  EXPECT_GT(cmd.linear_x, 0.0);
  EXPECT_NEAR(cmd.angular_z, 0.0, 1e-6);
}

TEST_F(RegulatedPurePursuitTest, computeVelocityCurvedPath)
{
  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path plan = path_utils::generate_path(robot_pose, 0.05, {
    std::make_unique<path_utils::Straight>(1.0),
    std::make_unique<path_utils::LeftTurn>(1.0),
    std::make_unique<path_utils::Straight>(2.0)
  });

  PoseStamped goal = plan.poses.back();
  Twist2D speed{0.3, 0.0, 0.0};

  VelocityCommand cmd = controller_->computeVelocityCommands(
    robot_pose, speed, goal_checker_.get(), plan, goal);

  EXPECT_GT(cmd.linear_x, 0.0);
}

TEST_F(RegulatedPurePursuitTest, computeVelocityWithCollisionDetection)
{
  config_.use_collision_detection = true;
  config_.max_allowed_time_to_collision_up_to_carrot = 2.0;
  controller_->configure(config_, costmap_.get(), 20.0);

  costmap_->fillRect(0.3, -0.2, 0.3, 0.4, costmap_values::LETHAL_OBSTACLE);

  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path plan = path_utils::generate_path(robot_pose, 0.05, {
    std::make_unique<path_utils::Straight>(5.0)
  });

  PoseStamped goal = plan.poses.back();
  Twist2D speed{0.5, 0.0, 0.0};

  EXPECT_THROW(
    controller_->computeVelocityCommands(
      robot_pose, speed, goal_checker_.get(), plan, goal),
    NoValidControl);
}

TEST_F(RegulatedPurePursuitTest, rotateToPath)
{
  PoseStamped carrot;
  carrot.pose = {0.0, 1.0, 0.0};

  double angle_to_path = 0.0;
  double x_vel_sign = 1.0;
  bool should_rotate = controller_->shouldRotateToPath(carrot, angle_to_path, x_vel_sign);

  config_.use_rotate_to_heading = true;
  config_.rotate_to_heading_min_angle = 0.5;
  controller_->configure(config_, costmap_.get(), 20.0);

  should_rotate = controller_->shouldRotateToPath(carrot, angle_to_path, x_vel_sign);
  EXPECT_TRUE(should_rotate);
  EXPECT_NEAR(angle_to_path, M_PI / 2.0, 1e-9);
}

TEST_F(RegulatedPurePursuitTest, rotateToHeading)
{
  double linear_vel = 0.5;
  double angular_vel = 0.0;
  Twist2D curr_speed{0.0, 0.0, 0.0};

  controller_->rotateToHeading(linear_vel, angular_vel, M_PI / 2.0, curr_speed);

  EXPECT_NEAR(linear_vel, 0.0, 1e-9);
  EXPECT_GT(angular_vel, 0.0);
}

TEST_F(RegulatedPurePursuitTest, setSpeedLimitPercentage)
{
  controller_->setSpeedLimit(50.0, true);
  EXPECT_NEAR(controller_->getConfig().max_linear_vel, 0.25, 1e-9);

  controller_->setSpeedLimit(0.0, false);
  EXPECT_NEAR(controller_->getConfig().max_linear_vel, 0.5, 1e-9);
}

TEST_F(RegulatedPurePursuitTest, setSpeedLimitAbsolute)
{
  controller_->setSpeedLimit(0.3, false);
  EXPECT_NEAR(controller_->getConfig().max_linear_vel, 0.3, 1e-9);

  controller_->setSpeedLimit(costmap_values::NO_SPEED_LIMIT, false);
  EXPECT_NEAR(controller_->getConfig().max_linear_vel, 0.5, 1e-9);
}

TEST_F(RegulatedPurePursuitTest, resetClearsState)
{
  controller_->reset();
  EXPECT_NO_THROW(controller_->reset());
}

TEST_F(RegulatedPurePursuitTest, dynamicWindowMode)
{
  config_.use_dynamic_window = true;
  config_.max_linear_vel = 0.5;
  config_.min_linear_vel = -0.5;
  config_.max_angular_vel = 1.0;
  config_.min_angular_vel = -1.0;
  config_.max_linear_accel = 0.5;
  config_.max_linear_decel = -1.0;
  config_.max_angular_accel = 1.0;
  config_.max_angular_decel = -2.0;
  controller_->configure(config_, costmap_.get(), 20.0);

  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path plan = path_utils::generate_path(robot_pose, 0.05, {
    std::make_unique<path_utils::Straight>(5.0)
  });

  PoseStamped goal = plan.poses.back();
  Twist2D speed{0.3, 0.0, 0.0};

  VelocityCommand cmd = controller_->computeVelocityCommands(
    robot_pose, speed, goal_checker_.get(), plan, goal);

  EXPECT_GE(cmd.linear_x, 0.0);
  EXPECT_LE(cmd.linear_x, 0.5);
}

TEST_F(RegulatedPurePursuitTest, emptyPathThrowsException)
{
  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path empty_path;
  PoseStamped goal;
  Twist2D speed{0.0, 0.0, 0.0};

  EXPECT_THROW(
    controller_->computeVelocityCommands(
      robot_pose, speed, goal_checker_.get(), empty_path, goal),
    ControllerException);
}

TEST_F(RegulatedPurePursuitTest, approachGoalSlowsDown)
{
  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Path plan = path_utils::generate_path(robot_pose, 0.05, {
    std::make_unique<path_utils::Straight>(0.3)
  });

  PoseStamped goal = plan.poses.back();
  Twist2D speed{0.3, 0.0, 0.0};

  VelocityCommand cmd = controller_->computeVelocityCommands(
    robot_pose, speed, goal_checker_.get(), plan, goal);

  EXPECT_LE(cmd.linear_x, config_.max_linear_vel);
  EXPECT_GE(cmd.linear_x, config_.min_approach_linear_velocity);
}
