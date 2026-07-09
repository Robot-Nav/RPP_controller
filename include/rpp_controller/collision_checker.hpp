#ifndef RPP_CONTROLLER__COLLISION_CHECKER_HPP_
#define RPP_CONTROLLER__COLLISION_CHECKER_HPP_

#include "rpp_controller/controller_config.hpp"
#include "rpp_controller/costmap_interface.hpp"
#include "rpp_controller/types.hpp"

namespace rpp_controller
{

class CollisionChecker
{
public:
  CollisionChecker(CostmapInterface * costmap, const ControllerConfig * params);
  ~CollisionChecker() = default;

  bool isCollisionImminent(
    const PoseStamped & robot_pose,
    double linear_vel,
    double angular_vel,
    double carrot_dist,
    double dist_to_path_end);

  bool inCollision(double x, double y, double theta);

  double costAtPose(double x, double y);

private:
  CostmapInterface * costmap_;
  const ControllerConfig * params_;
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__COLLISION_CHECKER_HPP_
