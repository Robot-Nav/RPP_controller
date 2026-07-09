#ifndef RPP_CONTROLLER__COSTMAP_INTERFACE_HPP_
#define RPP_CONTROLLER__COSTMAP_INTERFACE_HPP_

#include <vector>
#include <string>
#include "rpp_controller/types.hpp"

namespace rpp_controller
{

namespace costmap_values
{
constexpr unsigned char FREE_SPACE = 0;
constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 252;
constexpr unsigned char LETHAL_OBSTACLE = 253;
constexpr unsigned char NO_INFORMATION = 255;
constexpr int NO_SPEED_LIMIT = 0;
}  // namespace costmap_values

class CostmapInterface
{
public:
  virtual ~CostmapInterface() = default;

  virtual bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const = 0;
  virtual unsigned char getCost(unsigned int mx, unsigned int my) const = 0;
  virtual double getResolution() const = 0;
  virtual double getSizeInMetersX() const = 0;
  virtual double getSizeInMetersY() const = 0;
  virtual double getInscribedRadius() const = 0;
  virtual double getCircumscribedRadius() const = 0;
  virtual bool isTrackingUnknown() const = 0;
  virtual const std::vector<Point2D> & getRobotFootprint() const = 0;
  virtual std::string getGlobalFrameID() const = 0;
  virtual std::string getBaseFrameID() const = 0;

  virtual double footprintCostAtPose(
    double x, double y, double theta,
    const std::vector<Point2D> & footprint) const = 0;
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__COSTMAP_INTERFACE_HPP_
