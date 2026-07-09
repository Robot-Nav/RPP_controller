#ifndef RPP_CONTROLLER__SIMPLE_COSTMAP_HPP_
#define RPP_CONTROLLER__SIMPLE_COSTMAP_HPP_

#include <cmath>
#include <vector>
#include "rpp_controller/costmap_interface.hpp"

namespace rpp_controller
{

class SimpleCostmap : public CostmapInterface
{
public:
  SimpleCostmap(
    double size_x, double size_y, double resolution,
    double inscribed_radius = 0.1, double circumscribed_radius = 0.2,
    const std::string & global_frame = "map",
    const std::string & base_frame = "base_link")
  : size_x_(size_x), size_y_(size_y), resolution_(resolution),
    inscribed_radius_(inscribed_radius),
    circumscribed_radius_(circumscribed_radius),
    global_frame_(global_frame), base_frame_(base_frame)
  {
    cells_x_ = static_cast<unsigned int>(size_x / resolution);
    cells_y_ = static_cast<unsigned int>(size_y / resolution);
    origin_x_ = -size_x / 2.0;
    origin_y_ = -size_y / 2.0;
    costmap_.assign(cells_x_ * cells_y_, costmap_values::FREE_SPACE);

    footprint_ = {
      {-inscribed_radius, -inscribed_radius},
      {-inscribed_radius, inscribed_radius},
      {inscribed_radius, inscribed_radius},
      {inscribed_radius, -inscribed_radius}
    };
  }

  void setCost(double wx, double wy, unsigned char cost)
  {
    unsigned int mx, my;
    if (worldToMap(wx, wy, mx, my)) {
      costmap_[my * cells_x_ + mx] = cost;
    }
  }

  void fillRect(double x, double y, double w, double h, unsigned char cost)
  {
    for (double dx = 0; dx <= w; dx += resolution_) {
      for (double dy = 0; dy <= h; dy += resolution_) {
        setCost(x + dx, y + dy, cost);
      }
    }
  }

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override
  {
    if (wx < origin_x_ || wy < origin_y_) {
      return false;
    }
    mx = static_cast<unsigned int>((wx - origin_x_) / resolution_);
    my = static_cast<unsigned int>((wy - origin_y_) / resolution_);
    return mx < cells_x_ && my < cells_y_;
  }

  unsigned char getCost(unsigned int mx, unsigned int my) const override
  {
    if (mx >= cells_x_ || my >= cells_y_) {
      return costmap_values::NO_INFORMATION;
    }
    return costmap_[my * cells_x_ + mx];
  }

  double getResolution() const override { return resolution_; }
  double getSizeInMetersX() const override { return size_x_; }
  double getSizeInMetersY() const override { return size_y_; }
  double getInscribedRadius() const override { return inscribed_radius_; }
  double getCircumscribedRadius() const override { return circumscribed_radius_; }
  bool isTrackingUnknown() const override { return false; }
  const std::vector<Point2D> & getRobotFootprint() const override { return footprint_; }
  std::string getGlobalFrameID() const override { return global_frame_; }
  std::string getBaseFrameID() const override { return base_frame_; }

  double footprintCostAtPose(
    double x, double y, double theta,
    const std::vector<Point2D> & footprint) const override
  {
    double max_cost = 0.0;
    const double cos_t = std::cos(theta);
    const double sin_t = std::sin(theta);

    for (const auto & pt : footprint) {
      double px = x + pt.x * cos_t - pt.y * sin_t;
      double py = y + pt.x * sin_t + pt.y * cos_t;
      unsigned int mx, my;
      if (worldToMap(px, py, mx, my)) {
        double cost = static_cast<double>(getCost(mx, my));
        max_cost = std::max(max_cost, cost);
      }
    }
    return max_cost;
  }

private:
  double size_x_, size_y_, resolution_;
  double origin_x_, origin_y_;
  unsigned int cells_x_, cells_y_;
  double inscribed_radius_, circumscribed_radius_;
  std::string global_frame_, base_frame_;
  std::vector<unsigned char> costmap_;
  std::vector<Point2D> footprint_;
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__SIMPLE_COSTMAP_HPP_
