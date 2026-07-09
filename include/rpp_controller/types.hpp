#ifndef RPP_CONTROLLER__TYPES_HPP_
#define RPP_CONTROLLER__TYPES_HPP_

#include <string>
#include <vector>

namespace rpp_controller
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct Twist2D
{
  double linear_x{0.0};
  double linear_y{0.0};
  double angular_z{0.0};
};

struct PoseStamped
{
  Pose2D pose;
  std::string frame_id;
  double timestamp{0.0};
};

struct Path
{
  std::vector<PoseStamped> poses;
  std::string frame_id;
};

struct VelocityCommand
{
  double linear_x{0.0};
  double angular_z{0.0};
  std::string frame_id;
  double timestamp{0.0};
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__TYPES_HPP_
