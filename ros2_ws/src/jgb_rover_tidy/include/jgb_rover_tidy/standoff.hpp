// Where to stand in front of an object before the camera-guided approach. No ROS types.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace jgb_rover_tidy
{

struct Point2 {double x{0.0}, y{0.0};};
struct Pose2 {double x{0.0}, y{0.0}, yaw{0.0};};

/// Occupancy values as nav2 publishes its costmap: 100 = obstacle, 99 = robot centre must not be here, -1 = unknown.
struct Grid
{
  int width{0}, height{0};
  double resolution{0.05}, origin_x{0.0}, origin_y{0.0};
  std::vector<int8_t> data;

  int at(double x, double y) const;      // -1 outside the grid
};

struct StandoffConfig
{
  double distance{0.60};                 // m, object in front of the axle when the approach starts
  double stop{0.19};                     // m, the same when it ends (jgb_rover_tasks ApproachConfig.stop_x)
  double ignore_radius{0.07};            // m around the object: obstacles there are the object itself
  double margin{0.03};                   // m around the robot's outline
  int directions{24};
};

/// The outline at `pose`, grown by `margin`, touches no obstacle and no unknown cell (except near `ignore`).
bool footprint_free(
  const Grid & grid, const std::vector<Point2> & footprint, const Pose2 & pose, double margin,
  const Point2 * ignore = nullptr, double ignore_radius = 0.0);

/// The nearest pose to `robot` that faces `target` and from which the straight way up to it is free.
std::optional<Pose2> choose_standoff(
  const Grid & grid, const std::vector<Point2> & footprint, const Point2 & target, const Pose2 & robot,
  const StandoffConfig & config = {});

}  // namespace jgb_rover_tidy
