#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "rpp_controller/types.hpp"
#include "path_utils/path_utils.hpp"

using namespace rpp_controller;

TEST(PathUtilsTest, straightLine)
{
  PoseStamped start;
  start.pose = {0.0, 0.0, 0.0};
  start.frame_id = "map";

  Path path = path_utils::generate_path(start, 0.1, {
    std::make_unique<path_utils::Straight>(1.0)
  });

  ASSERT_GT(path.poses.size(), 1u);
  EXPECT_NEAR(path.poses.back().pose.x, 1.0, 0.15);
  EXPECT_NEAR(path.poses.back().pose.y, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.theta, 0.0, 1e-9);
}

TEST(PathUtilsTest, leftTurn)
{
  PoseStamped start;
  start.pose = {0.0, 0.0, 0.0};
  start.frame_id = "map";

  Path path = path_utils::generate_path(start, 0.1, {
    std::make_unique<path_utils::LeftTurn>(1.0)
  });

  ASSERT_GT(path.poses.size(), 1u);
  EXPECT_NEAR(path.poses.back().pose.theta, M_PI / 2.0, 0.15);
}

TEST(PathUtilsTest, rightTurn)
{
  PoseStamped start;
  start.pose = {0.0, 0.0, 0.0};
  start.frame_id = "map";

  Path path = path_utils::generate_path(start, 0.1, {
    std::make_unique<path_utils::RightTurn>(1.0)
  });

  ASSERT_GT(path.poses.size(), 1u);
  EXPECT_NEAR(path.poses.back().pose.theta, -M_PI / 2.0, 0.15);
}

TEST(PathUtilsTest, leftCircle)
{
  PoseStamped start;
  start.pose = {0.0, 0.0, 0.0};
  start.frame_id = "map";

  Path path = path_utils::generate_path(start, 0.05, {
    std::make_unique<path_utils::LeftCircle>(1.0)
  });

  ASSERT_GT(path.poses.size(), 10u);
  EXPECT_NEAR(path.poses.back().pose.x, path.poses.front().pose.x, 0.15);
  EXPECT_NEAR(path.poses.back().pose.y, path.poses.front().pose.y, 0.15);
}

TEST(PathUtilsTest, complexPath)
{
  PoseStamped start;
  start.pose = {0.0, 0.0, 0.0};
  start.frame_id = "map";

  Path path = path_utils::generate_path(start, 0.05, {
    std::make_unique<path_utils::Straight>(1.0),
    std::make_unique<path_utils::LeftTurn>(0.5),
    std::make_unique<path_utils::Straight>(1.0)
  });

  ASSERT_GT(path.poses.size(), 10u);
  EXPECT_NEAR(path.poses.back().pose.theta, M_PI / 2.0, 0.15);
}
