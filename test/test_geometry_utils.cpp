#include <gtest/gtest.h>

#include "rpp_controller/geometry_utils.hpp"
#include "rpp_controller/types.hpp"

using namespace rpp_controller;

TEST(GeometryUtilsTest, normalizeAngle)
{
  EXPECT_NEAR(geometry_utils::normalizeAngle(0.0), 0.0, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(M_PI), M_PI, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(-M_PI), -M_PI, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(2.0 * M_PI), 0.0, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(3.0 * M_PI), M_PI, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(-3.0 * M_PI), -M_PI, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(M_PI / 2.0), M_PI / 2.0, 1e-9);
  EXPECT_NEAR(geometry_utils::normalizeAngle(5.0 * M_PI / 2.0), M_PI / 2.0, 1e-9);
}

TEST(GeometryUtilsTest, calculatePathLength)
{
  Path path;
  PoseStamped p1, p2, p3;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {1.0, 0.0, 0.0};
  p3.pose = {1.0, 1.0, 0.0};
  path.poses = {p1, p2, p3};

  EXPECT_NEAR(geometry_utils::calculatePathLength(path), 2.0, 1e-9);
}

TEST(GeometryUtilsTest, calculatePathLengthEmpty)
{
  Path path;
  EXPECT_NEAR(geometry_utils::calculatePathLength(path), 0.0, 1e-9);
}

TEST(GeometryUtilsTest, transformPathToRobotFrame)
{
  Path global_path;
  PoseStamped p1, p2;
  p1.pose = {1.0, 0.0, 0.0};
  p2.pose = {2.0, 0.0, 0.0};
  global_path.poses = {p1, p2};

  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  Path transformed = geometry_utils::transformPathToRobotFrame(global_path, robot_pose);

  ASSERT_EQ(transformed.poses.size(), 2u);
  EXPECT_NEAR(transformed.poses[0].pose.x, 1.0, 1e-9);
  EXPECT_NEAR(transformed.poses[0].pose.y, 0.0, 1e-9);
  EXPECT_NEAR(transformed.poses[1].pose.x, 2.0, 1e-9);
  EXPECT_NEAR(transformed.poses[1].pose.y, 0.0, 1e-9);
}

TEST(GeometryUtilsTest, transformPathToRobotFrameRotated)
{
  Path global_path;
  PoseStamped p1;
  p1.pose = {1.0, 0.0, 0.0};
  global_path.poses = {p1};

  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, M_PI / 2.0};
  Path transformed = geometry_utils::transformPathToRobotFrame(global_path, robot_pose);

  ASSERT_EQ(transformed.poses.size(), 1u);
  EXPECT_NEAR(transformed.poses[0].pose.x, 0.0, 1e-9);
  EXPECT_NEAR(transformed.poses[0].pose.y, -1.0, 1e-9);
}

TEST(GeometryUtilsTest, transformPathToRobotFramePrunesBehind)
{
  Path global_path;
  PoseStamped p1, p2, p3, p4;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {1.0, 0.0, 0.0};
  p3.pose = {2.0, 0.0, 0.0};
  p4.pose = {3.0, 0.0, 0.0};
  global_path.poses = {p1, p2, p3, p4};

  PoseStamped robot_pose;
  robot_pose.pose = {2.0, 0.0, 0.0};
  Path transformed = geometry_utils::transformPathToRobotFrame(global_path, robot_pose);

  ASSERT_EQ(transformed.poses.size(), 2u);
  EXPECT_NEAR(transformed.poses[0].pose.x, 0.0, 1e-9);
  EXPECT_NEAR(transformed.poses[1].pose.x, 1.0, 1e-9);
}

TEST(GeometryUtilsTest, transformPathToRobotFrameEmpty)
{
  Path global_path;
  PoseStamped robot_pose;
  robot_pose.pose = {0.0, 0.0, 0.0};
  Path transformed = geometry_utils::transformPathToRobotFrame(global_path, robot_pose);
  ASSERT_TRUE(transformed.poses.empty());
}

TEST(GeometryUtilsTest, getLookAheadPointOnPath)
{
  Path path;
  PoseStamped p1, p2, p3;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {0.5, 0.0, 0.0};
  p3.pose = {2.0, 0.0, 0.0};
  path.poses = {p1, p2, p3};

  PoseStamped la = geometry_utils::getLookAheadPoint(1.0, path);
  EXPECT_NEAR(la.pose.x, 1.0, 1e-9);
  EXPECT_NEAR(la.pose.y, 0.0, 1e-9);
}

TEST(GeometryUtilsTest, getLookAheadPointBeyondPath)
{
  Path path;
  PoseStamped p1, p2;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {0.5, 0.0, 0.0};
  path.poses = {p1, p2};

  PoseStamped la = geometry_utils::getLookAheadPoint(1.0, path);
  EXPECT_NEAR(la.pose.x, 0.5, 1e-9);
  EXPECT_NEAR(la.pose.y, 0.0, 1e-9);
}

TEST(GeometryUtilsTest, getLookAheadPointInterpolate)
{
  Path path;
  PoseStamped p1, p2;
  p1.pose = {0.0, 0.0, 0.0};
  p2.pose = {0.5, 0.0, 0.0};
  path.poses = {p1, p2};

  PoseStamped la = geometry_utils::getLookAheadPoint(1.0, path, true);
  EXPECT_NEAR(la.pose.x, 1.0, 1e-9);
  EXPECT_NEAR(la.pose.y, 0.0, 1e-9);
}

TEST(GeometryUtilsTest, getLookAheadPointEmpty)
{
  Path path;
  PoseStamped la = geometry_utils::getLookAheadPoint(1.0, path);
  EXPECT_NEAR(la.pose.x, 0.0, 1e-9);
  EXPECT_NEAR(la.pose.y, 0.0, 1e-9);
}

TEST(GeometryUtilsTest, getLookAheadPointSingle)
{
  Path path;
  PoseStamped p1;
  p1.pose = {0.3, 0.4, 0.0};
  path.poses = {p1};

  PoseStamped la = geometry_utils::getLookAheadPoint(1.0, path);
  EXPECT_NEAR(la.pose.x, 0.3, 1e-9);
  EXPECT_NEAR(la.pose.y, 0.4, 1e-9);
}
