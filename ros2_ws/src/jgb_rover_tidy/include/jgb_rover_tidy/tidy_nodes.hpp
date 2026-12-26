// Behaviour tree nodes for tidying up, and the state they share.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection3_d_array.hpp"

#include "jgb_rover_tidy/task_list.hpp"

namespace jgb_rover_tidy
{

/// What the robot knows. The tree runs in one thread, together with the callbacks.
class World
{
public:
  explicit World(rclcpp::Node::SharedPtr node);

  std::optional<Pose2> robot() const;                      // in the map
  void event(const std::string & what, const std::string & details = "");    // log + /tidy/events

  rclcpp::Node::SharedPtr node;
  std::vector<Point2> objects;
  std::vector<double> radii;               // m, of the same objects
  std::optional<Tray> tray;
  std::optional<Grid> costmap;
  std::vector<Point2> footprint;
  std::vector<Pose2> viewpoints;
  size_t next_viewpoint{0};
  TaskList tasks;
  bool holding{false};
  int picked{0}, delivered{0};

private:
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr objects_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tray_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
};

void register_nodes(BT::BehaviorTreeFactory & factory, const std::shared_ptr<World> & world);

}  // namespace jgb_rover_tidy
