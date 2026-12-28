#include <gtest/gtest.h>

#include <array>
#include <memory>
#include <vector>

#include "jgb_rover_costmap/objects_layer.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

using jgb_rover_costmap::ObjectsLayer;
using nav2_costmap_2d::LETHAL_OBSTACLE;

class Layer : public ::testing::Test
{
protected:
  Layer()
  : node(std::make_shared<nav2_util::LifecycleNode>("test_objects_layer")), tf(node->get_clock()),
    costmap("map", false, false), layer(std::make_shared<ObjectsLayer>())
  {
    costmap.resizeMap(133, 133, 0.03, -2.0, -2.0);
    layer->initialize(&costmap, "objects_layer", &tf, node, nullptr);
    costmap.addPlugin(layer);
    std::vector<geometry_msgs::msg::Point> outline(4);
    const double x[] = {0.135, -0.175, -0.175, 0.135}, y[] = {0.155, 0.155, -0.155, -0.155};
    for (int i = 0; i < 4; ++i) {
      outline[i].x = x[i];
      outline[i].y = y[i];
    }
    costmap.setFootprint(outline);
  }

  void remember(std::vector<std::array<double, 3>> objects)          // x, y, length
  {
    auto msg = std::make_shared<vision_msgs::msg::Detection3DArray>();
    msg->header.frame_id = "map";
    for (const auto & o : objects) {
      vision_msgs::msg::Detection3D d;
      d.bbox.center.position.x = o[0];
      d.bbox.center.position.y = o[1];
      d.bbox.size.x = o[2];
      d.bbox.size.y = d.bbox.size.z = 0.02;
      msg->detections.push_back(d);
    }
    layer->set_objects(msg);
  }

  bool blocked(double x, double y)
  {
    unsigned int i, j;
    EXPECT_TRUE(costmap.getCostmap()->worldToMap(x, y, i, j));
    return costmap.getCostmap()->getCost(i, j) == LETHAL_OBSTACLE;
  }

  std::shared_ptr<nav2_util::LifecycleNode> node;
  tf2_ros::Buffer tf;
  nav2_costmap_2d::LayeredCostmap costmap;
  std::shared_ptr<ObjectsLayer> layer;
};

TEST_F(Layer, MarksObjectsAndClearsThemWhenTheyAreGone)
{
  costmap.updateMap(0, 0, 0);
  EXPECT_FALSE(blocked(1.0, 0.5));
  remember({{1.0, 0.5, 0.12}, {-1.0, 0.0, 0.03}});
  costmap.updateMap(0, 0, 0);
  EXPECT_TRUE(blocked(1.0, 0.5));
  EXPECT_TRUE(blocked(1.0, 0.55));       // a pen may lie in any direction: the whole circle
  EXPECT_FALSE(blocked(1.0, 0.62));
  EXPECT_TRUE(blocked(-1.0, 0.0));
  remember({{-1.0, 0.0, 0.03}});         // picked up
  costmap.updateMap(0, 0, 0);
  EXPECT_FALSE(blocked(1.0, 0.5));
  EXPECT_TRUE(blocked(-1.0, 0.0));
}

TEST_F(Layer, DoesNotTrapTheRobot)
{
  remember({{0.0, 0.19, 0.12}});
  costmap.updateMap(0, 0, 0);
  EXPECT_FALSE(blocked(0.0, 0.19));      // touches the outline
  costmap.updateMap(0, -0.3, 0);
  EXPECT_TRUE(blocked(0.0, 0.19));       // the robot has moved away
  costmap.updateMap(0.05, 0.02, 1.5708);     // now the front touches it
  EXPECT_FALSE(blocked(0.0, 0.19));
}

TEST_F(Layer, DoesNotTrapTheRobotByRoundingToCells)
{
  remember({{0.0, 0.245, 0.12}});        // its circle ends 3 cm beside the outline, but reaches into the same cells
  costmap.updateMap(0, 0, 0);
  EXPECT_FALSE(blocked(0.0, 0.245));
  remember({{0.0, 0.275, 0.12}});        // 6 cm: a real obstacle
  costmap.updateMap(0, 0, 0);
  EXPECT_TRUE(blocked(0.0, 0.275));
}

TEST_F(Layer, KeepsObjectsAfterClearCostmap)
{
  remember({{1.0, 0.5, 0.04}});
  costmap.updateMap(0, 0, 0);
  layer->reset();
  costmap.updateMap(0, 0, 0);
  EXPECT_TRUE(blocked(1.0, 0.5));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int code = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return code;
}
