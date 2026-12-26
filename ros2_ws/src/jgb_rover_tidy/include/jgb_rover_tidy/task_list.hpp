// Which object to fetch next. No ROS types.
#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "jgb_rover_tidy/standoff.hpp"

namespace jgb_rover_tidy
{

struct Tray
{
  Pose2 pose;                            // middle of the front wall, x into the tray
  double depth{0.17}, width{0.20};       // m, outer (jgb_rover_tasks tray_core.py)

  bool contains(const Point2 & p, double margin) const;
  Pose2 standoff(double distance) const;       // in front of it, facing it
};

/// Counts the tries per place, not per object number: the memory may give an object a new number.
class TaskList
{
public:
  explicit TaskList(int max_tries = 3, double same_place = 0.12)
  : max_tries_(max_tries), same_place_(same_place) {}

  /// Nearest object to the robot that is not in the tray, has tries left and can be reached (`standoff` gives a
  /// pose). Fewest tries first. Counts as a try.
  struct Choice {Point2 object; Pose2 standoff;};
  std::optional<Choice> next(
    const std::vector<Point2> & objects, const Pose2 & robot, const Tray & tray,
    const std::function<std::optional<Pose2>(const Point2 &)> & standoff);

  void done(const Point2 & object);      // picked up: forget the tries made at this place
  int tries(const Point2 & object) const;

private:
  struct Entry {Point2 place; int tries;};
  int max_tries_;
  double same_place_;
  std::vector<Entry> entries_;
};

}  // namespace jgb_rover_tidy
