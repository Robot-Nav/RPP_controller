#ifndef RPP_CONTROLLER__GOAL_CHECKER_INTERFACE_HPP_
#define RPP_CONTROLLER__GOAL_CHECKER_INTERFACE_HPP_

#include "rpp_controller/types.hpp"

namespace rpp_controller
{

class GoalCheckerInterface
{
public:
  virtual ~GoalCheckerInterface() = default;

  virtual bool isGoalXYReached(
    const Pose2D & robot_pose,
    const Pose2D & goal_pose,
    const Twist2D & speed,
    const Path & transformed_plan) const = 0;
};

class SimpleGoalChecker : public GoalCheckerInterface
{
public:
  explicit SimpleGoalChecker(double xy_goal_tolerance = 0.25)
  : xy_goal_tolerance_(xy_goal_tolerance) {}

  bool isGoalXYReached(
    const Pose2D & robot_pose,
    const Pose2D & goal_pose,
    const Twist2D & /*speed*/,
    const Path & /*transformed_plan*/) const override
  {
    double dx = robot_pose.x - goal_pose.x;
    double dy = robot_pose.y - goal_pose.y;
    return (dx * dx + dy * dy) <= (xy_goal_tolerance_ * xy_goal_tolerance_);
  }

private:
  double xy_goal_tolerance_;
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__GOAL_CHECKER_INTERFACE_HPP_
