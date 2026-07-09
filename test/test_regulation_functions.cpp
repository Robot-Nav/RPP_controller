#include <gtest/gtest.h>

#include "rpp_controller/regulation_functions.hpp"
#include "rpp_controller/simple_costmap.hpp"

using namespace rpp_controller;

TEST(RegulationFunctionsTest, curvatureConstraintNoScaling)
{
  double result = heuristics::curvatureConstraint(0.5, 0.1, 0.9);
  double radius = std::fabs(1.0 / 0.1);
  EXPECT_GT(radius, 0.9);
  EXPECT_NEAR(result, 0.5, 1e-9);
}

TEST(RegulationFunctionsTest, curvatureConstraintScaling)
{
  double curvature = 1.0 / 0.5;
  double result = heuristics::curvatureConstraint(0.5, curvature, 0.9);
  EXPECT_LT(result, 0.5);
  EXPECT_GT(result, 0.0);
}

TEST(RegulationFunctionsTest, approachVelocityScalingFactorFar)
{
  Path path;
  for (int i = 0; i <= 10; ++i) {
    PoseStamped p;
    p.pose = {static_cast<double>(i), 0.0, 0.0};
    path.poses.push_back(p);
  }
  double factor = heuristics::approachVelocityScalingFactor(path, 1.0);
  EXPECT_NEAR(factor, 1.0, 1e-9);
}

TEST(RegulationFunctionsTest, approachVelocityScalingFactorNear)
{
  Path path;
  for (int i = 0; i <= 3; ++i) {
    PoseStamped p;
    p.pose = {static_cast<double>(i) * 0.1, 0.0, 0.0};
    path.poses.push_back(p);
  }
  double factor = heuristics::approachVelocityScalingFactor(path, 1.0);
  EXPECT_LT(factor, 1.0);
  EXPECT_GT(factor, 0.0);
}

TEST(RegulationFunctionsTest, approachVelocityConstraint)
{
  Path path;
  PoseStamped p1, p2;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {0.1, 0.0, 0.0};
  path.poses = {p1, p2};

  double result = heuristics::approachVelocityConstraint(0.5, path, 0.05, 1.0);
  EXPECT_LE(result, 0.5);
  EXPECT_GE(result, 0.05);
}

TEST(RegulationFunctionsTest, costConstraintFreeSpace)
{
  SimpleCostmap costmap(10.0, 10.0, 0.05);
  ControllerConfig config;
  double result = heuristics::costConstraint(
    0.5, static_cast<double>(costmap_values::FREE_SPACE), &costmap, &config);
  EXPECT_NEAR(result, 0.5, 1e-9);
}

TEST(RegulationFunctionsTest, costConstraintNoInformation)
{
  SimpleCostmap costmap(10.0, 10.0, 0.05);
  ControllerConfig config;
  double result = heuristics::costConstraint(
    0.5, static_cast<double>(costmap_values::NO_INFORMATION), &costmap, &config);
  EXPECT_NEAR(result, 0.5, 1e-9);
}
