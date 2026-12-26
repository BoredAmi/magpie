#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "jgb_rover_tidy/standoff.hpp"
#include "jgb_rover_tidy/task_list.hpp"
#include "jgb_rover_tidy/tidy_nodes.hpp"

using namespace jgb_rover_tidy;  // NOLINT

namespace
{
const std::vector<Point2> kOutline{{0.135, 0.06}, {0.0, 0.155}, {-0.175, 0.05}, {-0.175, -0.05}, {0.0, -0.155},
  {0.135, -0.06}};

Grid room()                              // 4 x 4 m, free, centred on the origin
{
  Grid g{80, 80, 0.05, -2.0, -2.0, {}};
  g.data.assign(6400, 0);
  return g;
}

void block(Grid & g, double x0, double x1, double y0, double y1)
{
  for (double x = x0 + 0.025; x < x1; x += 0.05) {
    for (double y = y0 + 0.025; y < y1; y += 0.05) {
      g.data[static_cast<int>((y + 2.0) / 0.05) * 80 + static_cast<int>((x + 2.0) / 0.05)] = 100;
    }
  }
}
}  // namespace

TEST(Standoff, FacesTheObjectFromTheRobotsSide)
{
  const auto p = choose_standoff(room(), kOutline, {1.0, 0.0}, {-1.0, 0.0, 0.0});
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 0.4, 1e-6);
  EXPECT_NEAR(p->yaw, 0.0, 1e-6);
}

TEST(Standoff, IgnoresTheObjectItselfButNotTheWallBehindIt)
{
  Grid g = room();
  block(g, 0.95, 1.05, -0.05, 0.05);     // the object, seen by the camera scan
  ASSERT_TRUE(choose_standoff(g, kOutline, {1.0, 0.0}, {-1.0, 0.0, 0.0}));
  block(g, -2.0, 0.7, -2.0, 2.0);        // the robot's side is full: come from elsewhere
  const auto p = choose_standoff(g, kOutline, {1.0, 0.0}, {-1.0, 0.0, 0.0});
  ASSERT_TRUE(p);
  EXPECT_GT(p->x, 0.8);
}

TEST(Standoff, APenMarkedByTheObjectsLayerDoesNotBlockItself)
{
  // jgb_rover_costmap marks every cell that a circle around the pen touches. Try all positions relative to the cells.
  const double radius = 0.06;
  StandoffConfig config;
  config.ignore_radius = std::max(config.ignore_radius, radius + 0.03);          // as ChooseObject does
  for (int k = 0; k < 100; ++k) {
    Grid g{134, 134, 0.03, -2.0, -2.0, {}};
    g.data.assign(134 * 134, 0);
    const Point2 pen{0.5 + 0.003 * (k % 10), 0.003 * (k / 10)};
    for (int j = 0; j < 134; ++j) {
      for (int i = 0; i < 134; ++i) {
        const double dx = std::abs(-2.0 + (i + 0.5) * 0.03 - pen.x), dy = std::abs(-2.0 + (j + 0.5) * 0.03 - pen.y);
        if (std::hypot(std::max(dx - 0.015, 0.0), std::max(dy - 0.015, 0.0)) <= radius) {
          g.data[j * 134 + i] = 100;
        }
      }
    }
    EXPECT_TRUE(choose_standoff(g, kOutline, pen, {-1.0, 0.0, 0.0}, config)) << "offset " << k;
  }
}

TEST(Standoff, NoneInUnknownOrClosedSpace)
{
  Grid g = room();
  g.data.assign(6400, -1);
  EXPECT_FALSE(choose_standoff(g, kOutline, {1.0, 0.0}, {-1.0, 0.0, 0.0}));
  g = room();
  block(g, 0.75, 1.25, -0.25, -0.10);    // object in a corner of furniture on all sides
  block(g, 0.75, 1.25, 0.10, 0.25);
  block(g, 0.75, 0.90, -0.25, 0.25);
  block(g, 1.10, 1.25, -0.25, 0.25);
  EXPECT_FALSE(choose_standoff(g, kOutline, {1.0, 0.0}, {-1.0, 0.0, 0.0}));
}

TEST(Tasks, NearestFirstThenFewestTriesAndNeverTheTray)
{
  TaskList tasks(2);
  Tray tray;
  tray.pose = {1.0, 1.0, 0.0};
  const std::vector<Point2> objects{{1.08, 1.0}, {2.0, 0.0}, {0.5, 0.0}};
  const auto reachable = [](const Point2 & o) {return std::optional<Pose2>({o.x - 0.6, o.y, 0.0});};
  std::vector<double> order;
  while (const auto c = tasks.next(objects, {}, tray, reachable)) {
    order.push_back(c->object.x);
    ASSERT_LE(order.size(), 4u);
  }
  EXPECT_EQ(order, (std::vector<double>{0.5, 2.0, 0.5, 2.0}));
  tasks.done({0.5, 0.0});
  EXPECT_EQ(tasks.tries({0.5, 0.0}), 0);
  EXPECT_FALSE(tasks.next(objects, {}, tray, [](const Point2 &) {return std::optional<Pose2>();}));
}

TEST(Tray, StandoffFacesIt)
{
  Tray tray;
  tray.pose = {1.0, 0.0, M_PI / 2};
  EXPECT_NEAR(tray.standoff(0.6).y, -0.6, 1e-9);
  EXPECT_TRUE(tray.contains({1.0, 0.1}, 0.0));
  EXPECT_FALSE(tray.contains({1.0, -0.1}, 0.05));
}

TEST(Tree, FileLoadsAndEndsWhenThereIsNothingToDo)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_tidy");
  auto world = std::make_shared<World>(node);
  BT::BehaviorTreeFactory factory;
  register_nodes(factory, world);
  auto tree = factory.createTreeFromFile(TREE_FILE);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  rclcpp::shutdown();
}
