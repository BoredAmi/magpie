// Nav2 costmap layer: marks the objects in the memory (/objects/map) as obstacles.
//
// The scans look over them: a pen is 2 cm high, /visual_scan starts at 3 cm and the lidar beam is higher still.
// Without this layer the robot drives over small objects or knocks them away.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace jgb_rover_costmap
{

struct Disc {double x, y, radius;};

/// Smallest distance from (x, y) to the outline of a polygon; 0 inside it.
double distance_to_polygon(const std::vector<geometry_msgs::msg::Point> & polygon, double x, double y);

class ObjectsLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(double x, double y, double yaw, double * x0, double * y0, double * x1, double * y1) override;
  void updateCosts(nav2_costmap_2d::Costmap2D & master, int i0, int j0, int i1, int j1) override;
  void reset() override;
  bool isClearable() override {return false;}

  void set_objects(vision_msgs::msg::Detection3DArray::ConstSharedPtr objects);

private:
  std::vector<Disc> discs(double x, double y, double yaw);

  double min_radius_{0.02};
  std::mutex mutex_;                     // the subscription runs in another thread than the map updates
  vision_msgs::msg::Detection3DArray::ConstSharedPtr objects_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
  std::vector<Disc> discs_, before_;     // in the frame of this costmap: now, and in the last update
};

}  // namespace jgb_rover_costmap
