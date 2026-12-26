#include "jgb_rover_tidy/task_list.hpp"

#include <algorithm>
#include <cmath>

namespace jgb_rover_tidy
{

bool Tray::contains(const Point2 & p, double margin) const
{
  const double dx = p.x - pose.x, dy = p.y - pose.y, c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double u = c * dx + s * dy, v = -s * dx + c * dy;
  return u > -margin && u < depth + margin && std::abs(v) < width / 2 + margin;
}

Pose2 Tray::standoff(double distance) const
{
  return {pose.x - distance * std::cos(pose.yaw), pose.y - distance * std::sin(pose.yaw), pose.yaw};
}

int TaskList::tries(const Point2 & object) const
{
  int n = 0;
  for (const auto & e : entries_) {
    if (std::hypot(e.place.x - object.x, e.place.y - object.y) < same_place_) {
      n = std::max(n, e.tries);
    }
  }
  return n;
}

void TaskList::done(const Point2 & object)
{
  entries_.erase(
    std::remove_if(
      entries_.begin(), entries_.end(), [&](const Entry & e) {
        return std::hypot(e.place.x - object.x, e.place.y - object.y) < same_place_;
      }), entries_.end());
}

std::optional<TaskList::Choice> TaskList::next(
  const std::vector<Point2> & objects, const Pose2 & robot, const Tray & tray,
  const std::function<std::optional<Pose2>(const Point2 &)> & standoff)
{
  std::vector<Point2> open;
  for (const auto & o : objects) {
    if (!tray.contains(o, 0.08) && tries(o) < max_tries_) {
      open.push_back(o);
    }
  }
  std::stable_sort(
    open.begin(), open.end(), [&](const Point2 & a, const Point2 & b) {
      const int ta = tries(a), tb = tries(b);
      return ta != tb ? ta < tb :
             std::hypot(a.x - robot.x, a.y - robot.y) < std::hypot(b.x - robot.x, b.y - robot.y);
    });
  for (const auto & o : open) {
    if (const auto pose = standoff(o)) {
      const int n = tries(o) + 1;
      done(o);
      entries_.push_back({o, n});
      return Choice{o, *pose};
    }
  }
  return std::nullopt;
}

}  // namespace jgb_rover_tidy
