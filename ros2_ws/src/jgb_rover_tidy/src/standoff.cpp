#include "jgb_rover_tidy/standoff.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace jgb_rover_tidy
{
namespace
{

/// Signed distance of a point to a convex polygon with corners in either order, negative inside.
double polygon_distance(const std::vector<Point2> & poly, double x, double y)
{
  double outside = std::numeric_limits<double>::max();
  bool left = true, right = true;
  for (size_t i = 0; i < poly.size(); ++i) {
    const Point2 & a = poly[i];
    const Point2 & b = poly[(i + 1) % poly.size()];
    const double ex = b.x - a.x, ey = b.y - a.y, px = x - a.x, py = y - a.y;
    const double side = ex * py - ey * px;
    left = left && side >= 0.0;
    right = right && side <= 0.0;
    const double along = std::clamp((px * ex + py * ey) / std::max(ex * ex + ey * ey, 1e-12), 0.0, 1.0);
    outside = std::min(outside, std::hypot(px - along * ex, py - along * ey));
  }
  return (left || right) ? -outside : outside;
}

}  // namespace

int Grid::at(double x, double y) const
{
  const int c = static_cast<int>(std::floor((x - origin_x) / resolution));
  const int r = static_cast<int>(std::floor((y - origin_y) / resolution));
  if (c < 0 || r < 0 || c >= width || r >= height) {
    return -1;
  }
  return data[static_cast<size_t>(r) * width + c];
}

bool footprint_free(
  const Grid & grid, const std::vector<Point2> & footprint, const Pose2 & pose, double margin,
  const Point2 * ignore, double ignore_radius)
{
  double reach = 0.0;
  for (const auto & p : footprint) {
    reach = std::max(reach, std::hypot(p.x, p.y));
  }
  reach += margin;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw), half = grid.resolution / 2;
  for (double dx = -reach; dx <= reach; dx += grid.resolution) {
    for (double dy = -reach; dy <= reach; dy += grid.resolution) {
      if (polygon_distance(footprint, c * dx + s * dy, -s * dx + c * dy) > margin + half) {
        continue;
      }
      const double x = pose.x + dx, y = pose.y + dy;
      const int value = grid.at(x, y);
      if (value >= 0 && value < 100) {
        continue;
      }
      if (ignore && std::hypot(x - ignore->x, y - ignore->y) < ignore_radius) {
        continue;
      }
      return false;
    }
  }
  return true;
}

std::optional<Pose2> choose_standoff(
  const Grid & grid, const std::vector<Point2> & footprint, const Point2 & target, const Pose2 & robot,
  const StandoffConfig & config)
{
  std::optional<Pose2> best;
  double best_cost = std::numeric_limits<double>::max();
  for (int i = 0; i < config.directions; ++i) {
    const double yaw = 2.0 * M_PI * i / config.directions - M_PI;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const Pose2 start{target.x - config.distance * c, target.y - config.distance * s, yaw};
    const double cost = std::hypot(start.x - robot.x, start.y - robot.y);
    const int centre = grid.at(start.x, start.y);
    if (cost >= best_cost || centre < 0 || centre >= 99) {
      continue;
    }
    bool free = true;
    for (double d = config.distance; free && d > config.stop - 1e-9; d -= 0.04) {
      free = footprint_free(
        grid, footprint, {target.x - d * c, target.y - d * s, yaw}, config.margin, &target, config.ignore_radius);
    }
    if (free) {
      best = start;
      best_cost = cost;
    }
  }
  return best;
}

}  // namespace jgb_rover_tidy
