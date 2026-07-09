#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "rpp_controller/regulated_pure_pursuit_controller.hpp"
#include "rpp_controller/simple_costmap.hpp"
#include "rpp_controller/goal_checker_interface.hpp"

using namespace rpp_controller;

static Path generateStraightPath(double length, double spacing)
{
  Path path;
  path.frame_id = "map";
  for (double x = 0.0; x <= length; x += spacing) {
    PoseStamped ps;
    ps.pose = {x, 0.0, 0.0};
    ps.frame_id = "map";
    path.poses.push_back(ps);
  }
  return path;
}

int main()
{
  SimpleCostmap costmap(20.0, 20.0, 0.05, 0.15, 0.25);

  ControllerConfig config;
  config.max_linear_vel = 0.5;
  config.min_linear_vel = -0.5;
  config.lookahead_dist = 0.6;
  config.use_collision_detection = true;
  config.use_regulated_linear_velocity_scaling = true;
  config.regulated_linear_scaling_min_radius = 0.9;
  config.regulated_linear_scaling_min_speed = 0.25;
  config.use_rotate_to_heading = true;

  RegulatedPurePursuitController controller;
  controller.configure(config, &costmap, 20.0);

  SimpleGoalChecker goal_checker(0.15);

  Path plan = generateStraightPath(5.0, 0.05);
  PoseStamped goal = plan.poses.back();

  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  robot_pose.frame_id = "map";

  Twist2D current_speed{0.0, 0.0, 0.0};

  std::cout << "=== RPP Controller Simulation ===" << std::endl;
  std::cout << std::fixed << std::setprecision(4);
  std::cout << "Step    Robot X    Robot Y    Robot T    Linear V    Angular V" << std::endl;

  double dt = 0.05;
  for (int step = 0; step < 400; ++step) {
    VelocityCommand cmd;
    try {
      cmd = controller.computeVelocityCommands(
        robot_pose, current_speed, &goal_checker, plan, goal);
    } catch (const ControllerException & e) {
      std::cout << "Step " << step << ": " << e.what() << std::endl;
      break;
    }

    double x = robot_pose.pose.x;
    double y = robot_pose.pose.y;
    double theta = robot_pose.pose.theta;
    x += cmd.linear_x * std::cos(theta) * dt;
    y += cmd.linear_x * std::sin(theta) * dt;
    theta += cmd.angular_z * dt;
    robot_pose.pose = {x, y, theta};

    current_speed = Twist2D{cmd.linear_x, 0.0, cmd.angular_z};

    std::cout << std::setw(4) << step << "   "
              << std::setw(9) << x << "   "
              << std::setw(9) << y << "   "
              << std::setw(9) << theta << "   "
              << std::setw(9) << cmd.linear_x << "   "
              << std::setw(9) << cmd.angular_z << std::endl;

    double dx = x - goal.pose.x;
    double dy = y - goal.pose.y;
    if (std::sqrt(dx * dx + dy * dy) < 0.15) {
      std::cout << "Goal reached at step " << step << "!" << std::endl;
      break;
    }
  }

  return 0;
}
