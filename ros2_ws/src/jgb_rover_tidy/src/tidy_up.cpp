// tidy_up: runs trees/tidy.xml until every known object is in the tray and all search points were visited.
//
// Subscribes: /objects/map, /tray/pose, /global_costmap/costmap, TF
// Publishes:  /tidy/events (std_msgs/String: "<time> <event> <details>")
// Calls:      /navigate_to_pose (Nav2), /pick_object, /place_object (manipulation_server)
#include "jgb_rover_tidy/tidy_nodes.hpp"

namespace
{

int run(const rclcpp::Node::SharedPtr & node)
{
  const auto tree_file = node->declare_parameter("tree", std::string());
  auto world = std::make_shared<jgb_rover_tidy::World>(node);
  if (world->footprint.size() < 3 || tree_file.empty()) {
    RCLCPP_FATAL(node->get_logger(), "parameters footprint and tree are needed, see launch/tidy.launch.py");
    return 1;
  }

  rclcpp::WallRate rate(20.0);
  while (rclcpp::ok() && !(world->robot() && world->costmap)) {
    rclcpp::spin_some(node);
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 10000, "waiting for the map and Nav2");
    rate.sleep();
  }

  BT::BehaviorTreeFactory factory;
  jgb_rover_tidy::register_nodes(factory, world);
  auto tree = factory.createTreeFromFile(tree_file);
  world->event("start");
  auto status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    status = tree.tickRoot();
    rclcpp::spin_some(node);
    rate.sleep();
  }
  if (!rclcpp::ok()) {
    return 1;
  }
  world->event(
    "end", "picked " + std::to_string(world->picked) + " delivered " + std::to_string(world->delivered) +
    (world->holding ? " still holding an object" : "") + (world->tray ? "" : " no tray found"));
  for (int i = 0; i < 20 && rclcpp::ok(); ++i) {           // let the last message out
    rclcpp::spin_some(node);
    rate.sleep();
  }
  return !world->holding && world->picked == world->delivered && world->tray ? 0 : 2;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 1;
  try {
    code = run(std::make_shared<rclcpp::Node>("tidy_up"));
  } catch (const rclcpp::exceptions::RCLError &) {
    if (rclcpp::ok()) {                                    // Ctrl-C makes every ROS call throw; that is fine
      throw;
    }
  }
  rclcpp::shutdown();
  return code;
}
