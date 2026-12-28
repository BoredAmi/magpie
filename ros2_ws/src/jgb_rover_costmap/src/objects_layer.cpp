#include "jgb_rover_costmap/objects_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace jgb_rover_costmap
{

double distance_to_polygon(const std::vector<geometry_msgs::msg::Point> & polygon, double x, double y)
{
  double best = std::numeric_limits<double>::max();
  bool inside = false;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & a = polygon[j];
    const auto & b = polygon[i];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
    const double ex = b.x - a.x, ey = b.y - a.y;
    const double k = std::clamp(((x - a.x) * ex + (y - a.y) * ey) / std::max(ex * ex + ey * ey, 1e-12), 0.0, 1.0);
    best = std::min(best, std::hypot(x - a.x - k * ex, y - a.y - k * ey));
  }
  return inside ? 0.0 : best;
}

void ObjectsLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("ObjectsLayer: the node is gone");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/objects/map")));
  declareParameter("min_radius", rclcpp::ParameterValue(min_radius_));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".min_radius", min_radius_);
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  sub_ = node->create_subscription<vision_msgs::msg::Detection3DArray>(
    node->get_parameter(name_ + ".topic").as_string(), rclcpp::QoS(1).transient_local(),
    [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) {set_objects(std::move(msg));}, options);
  current_ = true;                       // no message yet means no objects: Nav2 must also run without the detector
}

void ObjectsLayer::set_objects(vision_msgs::msg::Detection3DArray::ConstSharedPtr objects)
{
  std::lock_guard<std::mutex> lock(mutex_);
  objects_ = std::move(objects);
}

void ObjectsLayer::reset()
{
  current_ = true;                       // the memory decides what is forgotten, not a "clear costmap" recovery
}

std::vector<Disc> ObjectsLayer::discs(double x, double y, double yaw)
{
  vision_msgs::msg::Detection3DArray::ConstSharedPtr objects;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    objects = objects_;
  }
  if (!objects || objects->detections.empty()) {
    return {};
  }
  tf2::Transform to_costmap = tf2::Transform::getIdentity();
  const auto frame = layered_costmap_->getGlobalFrameID();
  if (frame != objects->header.frame_id) {
    try {
      tf2::fromMsg(
        tf_->lookupTransform(frame, objects->header.frame_id, tf2::TimePointZero).transform, to_costmap);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "objects layer: %s", e.what());
      return discs_;                     // where they were a moment ago
    }
  }
  std::vector<Disc> out;
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double cell = std::sqrt(2.0) * layered_costmap_->getCostmap()->getResolution();
  for (const auto & d : objects->detections) {
    const auto & o = d.bbox.center.position;
    const tf2::Vector3 p = to_costmap * tf2::Vector3(o.x, o.y, o.z);
    const double radius = std::max(min_radius_, 0.5 * std::max(d.bbox.size.x, d.bbox.size.y));
    // An obstacle that touches the robot's own outline would only stop it from driving away. Nav2 compares whole
    // cells, so they already touch if both reach into the same cell: up to one cell diagonal apart.
    const double dx = p.x() - x, dy = p.y() - y;
    if (distance_to_polygon(getFootprint(), c * dx + s * dy, -s * dx + c * dy) > radius + cell) {
      out.push_back({p.x(), p.y(), radius});
    }
  }
  return out;
}

void ObjectsLayer::updateBounds(
  double x, double y, double yaw, double * x0, double * y0, double * x1, double * y1)
{
  if (!enabled_) {
    return;
  }
  before_ = discs_;
  discs_ = discs(x, y, yaw);
  for (const auto * list : {&before_, &discs_}) {          // the old places too, or they would never be cleared
    for (const auto & d : *list) {
      *x0 = std::min(*x0, d.x - d.radius);
      *y0 = std::min(*y0, d.y - d.radius);
      *x1 = std::max(*x1, d.x + d.radius);
      *y1 = std::max(*y1, d.y + d.radius);
    }
  }
}

void ObjectsLayer::updateCosts(nav2_costmap_2d::Costmap2D & master, int i0, int j0, int i1, int j1)
{
  if (!enabled_) {
    return;
  }
  const double half = master.getResolution() / 2;
  for (const auto & d : discs_) {
    int a, b, e, f;
    master.worldToMapEnforceBounds(d.x - d.radius, d.y - d.radius, a, b);
    master.worldToMapEnforceBounds(d.x + d.radius, d.y + d.radius, e, f);
    for (int j = std::max(b, j0); j <= std::min(f, j1 - 1); ++j) {
      for (int i = std::max(a, i0); i <= std::min(e, i1 - 1); ++i) {
        double wx, wy;
        master.mapToWorld(i, j, wx, wy);
        // every cell that the disc touches
        const double dx = std::max(std::abs(wx - d.x) - half, 0.0), dy = std::max(std::abs(wy - d.y) - half, 0.0);
        if (std::hypot(dx, dy) <= d.radius) {
          master.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
}

}  // namespace jgb_rover_costmap

PLUGINLIB_EXPORT_CLASS(jgb_rover_costmap::ObjectsLayer, nav2_costmap_2d::Layer)
