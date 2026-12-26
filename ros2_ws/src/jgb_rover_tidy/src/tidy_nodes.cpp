#include "jgb_rover_tidy/tidy_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "jgb_rover_interfaces/action/pick_object.hpp"
#include "jgb_rover_interfaces/action/place_object.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace jgb_rover_tidy
{
namespace
{

using BT::NodeStatus;
using jgb_rover_interfaces::action::PickObject;
using jgb_rover_interfaces::action::PlaceObject;
using nav2_msgs::action::NavigateToPose;
using WorldPtr = std::shared_ptr<World>;

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

std::string text(const Point2 & p)
{
  char s[48];
  std::snprintf(s, sizeof(s), "%.2f %.2f", p.x, p.y);
  return s;
}

/// Calls a ROS action. Derived classes fill in the goal and look at the result.
template<class ActionT>
class RosAction : public BT::StatefulActionNode
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using Handle = rclcpp_action::ClientGoalHandle<ActionT>;

  RosAction(
    const std::string & name, const BT::NodeConfiguration & config, WorldPtr world, const std::string & action,
    double timeout)
  : BT::StatefulActionNode(name, config), world_(std::move(world)), action_(action), timeout_(timeout),
    client_(rclcpp_action::create_client<ActionT>(world_->node, action)) {}

  NodeStatus onStart() override
  {
    typename ActionT::Goal goal;
    if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
      world_->event("error", action_ + " is not running");
      return NodeStatus::FAILURE;
    }
    if (!fill(goal)) {
      return NodeStatus::FAILURE;
    }
    goal_ = goal;
    cancelled_ = false;
    started_ = world_->node->now();
    send();
    return NodeStatus::RUNNING;
  }

  NodeStatus onRunning() override
  {
    if (rejected_) {                                       // Nav2 says no until all its parts have started
      const auto now = world_->node->now();
      if ((now - started_).seconds() > 20.0) {
        world_->event("error", action_ + " does not accept the goal");
        finished(false, nullptr);
        return NodeStatus::FAILURE;
      }
      if ((now - sent_).seconds() > 1.0) {
        send();
      }
      return NodeStatus::RUNNING;
    }
    if (result_) {
      return finished(result_->first, result_->second) ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
    }
    if (!cancelled_ && (world_->node->now() - started_).seconds() > timeout_) {
      world_->event("error", action_ + " took too long");
      if (handle_) {
        client_->async_cancel_goal(handle_);               // the server still has to answer
      } else {
        return NodeStatus::FAILURE;
      }
      cancelled_ = true;
    }
    if (cancelled_ && (world_->node->now() - started_).seconds() > timeout_ + 30.0) {
      return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    if (handle_ && !result_) {
      client_->async_cancel_goal(handle_);
    }
    ++goal_id_;
  }

protected:
  virtual bool fill(typename ActionT::Goal & goal) = 0;
  virtual bool finished(bool ok, const typename ActionT::Result::SharedPtr &) {return ok;}

  WorldPtr world_;

private:
  void send()
  {
    rejected_ = false;
    result_.reset();
    handle_.reset();
    sent_ = world_->node->now();
    const int id = ++goal_id_;                             // answers to an older goal are ignored
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [this, id](typename Handle::SharedPtr handle) {
        if (id == goal_id_) {
          if (handle) {
            handle_ = handle;
          } else {
            rejected_ = true;
          }
        }
      };
    options.result_callback = [this, id](const typename Handle::WrappedResult & r) {
        if (id == goal_id_) {
          result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED, r.result);
        }
      };
    client_->async_send_goal(goal_, options);
  }

  std::string action_;
  double timeout_;
  typename ActionT::Goal goal_;
  typename Client::SharedPtr client_;
  typename Handle::SharedPtr handle_;
  std::optional<std::pair<bool, typename ActionT::Result::SharedPtr>> result_;
  rclcpp::Time started_, sent_;
  int goal_id_{0};
  bool cancelled_{false}, rejected_{false};
};

class GoTo : public RosAction<NavigateToPose>
{
public:
  GoTo(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : RosAction(name, config, std::move(world), "navigate_to_pose", 120.0) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<Pose2>("pose")};}

protected:
  bool fill(NavigateToPose::Goal & goal) override
  {
    const auto pose = getInput<Pose2>("pose");
    if (!pose) {
      return false;
    }
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = world_->node->now();
    goal.pose.pose.position.x = pose->x;
    goal.pose.pose.position.y = pose->y;
    goal.pose.pose.orientation.z = std::sin(pose->yaw / 2);
    goal.pose.pose.orientation.w = std::cos(pose->yaw / 2);
    return true;
  }
  bool finished(bool ok, const NavigateToPose::Result::SharedPtr &) override
  {
    if (!ok) {
      world_->event("navigation_failed");
    }
    return ok;
  }
};

class Pick : public RosAction<PickObject>
{
public:
  Pick(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : RosAction(name, config, std::move(world), "pick_object", 150.0) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<Point2>("object")};}

protected:
  bool fill(PickObject::Goal & goal) override
  {
    const auto object = getInput<Point2>("object");
    if (!object) {
      return false;
    }
    object_ = *object;
    goal.expected.header.frame_id = "map";
    goal.expected.point.x = object_.x;
    goal.expected.point.y = object_.y;
    return true;
  }
  bool finished(bool ok, const PickObject::Result::SharedPtr & result) override
  {
    world_->holding = result && result->holding;
    world_->event(ok ? "picked" : "pick_failed", text(object_) + " " + (result ? result->message : "no answer"));
    if (ok) {
      ++world_->picked;
      world_->tasks.done(object_);
    }
    return ok;
  }

private:
  Point2 object_;
};

class Place : public RosAction<PlaceObject>
{
public:
  Place(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : RosAction(name, config, std::move(world), "place_object", 150.0) {}
  static BT::PortsList providedPorts() {return {};}

protected:
  bool fill(PlaceObject::Goal &) override {return true;}
  bool finished(bool ok, const PlaceObject::Result::SharedPtr & result) override
  {
    if (result) {
      world_->holding = result->holding;
    }
    world_->event(ok ? "delivered" : "place_failed", result ? result->message : "no answer");
    world_->delivered += ok;
    return ok;
  }
};

/// Picks the next object and the pose in front of it. Fails if there is nothing to do (yet).
class ChooseObject : public BT::SyncActionNode
{
public:
  ChooseObject(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : BT::SyncActionNode(name, config), world_(std::move(world)) {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<Point2>("object"), BT::OutputPort<Pose2>("pose")};}

  NodeStatus tick() override
  {
    const auto robot = world_->robot();
    if (world_->holding || !world_->tray || !world_->costmap || !robot) {
      return NodeStatus::FAILURE;
    }
    const auto choice = world_->tasks.next(
      world_->objects, *robot, *world_->tray, [&](const Point2 & o) {
        // The costmap contains the object itself: a circle from the objects layer, rounded up to whole cells.
        StandoffConfig config;
        for (size_t i = 0; i < world_->objects.size(); ++i) {
          if (std::hypot(world_->objects[i].x - o.x, world_->objects[i].y - o.y) < 1e-6) {
            config.ignore_radius = std::max(config.ignore_radius, world_->radii[i] + world_->costmap->resolution);
          }
        }
        return choose_standoff(*world_->costmap, world_->footprint, o, *robot, config);
      });
    if (!choice) {
      return NodeStatus::FAILURE;
    }
    world_->event("chosen", text(choice->object));
    setOutput("object", choice->object);
    setOutput("pose", choice->standoff);
    return NodeStatus::SUCCESS;
  }

private:
  WorldPtr world_;
};

/// Is there an object in the gripper?
class Holding : public BT::ConditionNode
{
public:
  Holding(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : BT::ConditionNode(name, config), world_(std::move(world)) {}
  static BT::PortsList providedPorts() {return {};}

  NodeStatus tick() override {return world_->holding ? NodeStatus::SUCCESS : NodeStatus::FAILURE;}

private:
  WorldPtr world_;
};

class TrayStandoff : public BT::SyncActionNode
{
public:
  TrayStandoff(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : BT::SyncActionNode(name, config), world_(std::move(world)) {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<Pose2>("pose")};}

  NodeStatus tick() override
  {
    if (!world_->tray || !world_->holding) {
      return NodeStatus::FAILURE;
    }
    setOutput("pose", world_->tray->standoff(0.65));
    return NodeStatus::SUCCESS;
  }

private:
  WorldPtr world_;
};

/// The next search point of the list. Fails when all were visited, or with an object in the gripper.
class NextViewpoint : public BT::SyncActionNode
{
public:
  NextViewpoint(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : BT::SyncActionNode(name, config), world_(std::move(world)) {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<Pose2>("pose")};}

  NodeStatus tick() override
  {
    if (world_->holding || world_->next_viewpoint >= world_->viewpoints.size()) {
      return NodeStatus::FAILURE;
    }
    const Pose2 & pose = world_->viewpoints[world_->next_viewpoint++];
    world_->event(
      "search", std::to_string(world_->next_viewpoint) + "/" + std::to_string(world_->viewpoints.size()));
    setOutput("pose", pose);
    return NodeStatus::SUCCESS;
  }

private:
  WorldPtr world_;
};

/// Stand still for a moment, so that the memory can take in what the camera sees.
class Look : public BT::StatefulActionNode
{
public:
  Look(const std::string & name, const BT::NodeConfiguration & config, WorldPtr world)
  : BT::StatefulActionNode(name, config), world_(std::move(world)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("seconds", 2.0, "")};}

  NodeStatus onStart() override
  {
    until_ = world_->node->now() + rclcpp::Duration::from_seconds(getInput<double>("seconds").value());
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    return world_->node->now() >= until_ ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  WorldPtr world_;
  rclcpp::Time until_;
};

template<class NodeT>
void add(BT::BehaviorTreeFactory & factory, const std::string & id, const WorldPtr & world)
{
  factory.registerBuilder<NodeT>(
    id, [world](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<NodeT>(name, config, world);
    });
}

}  // namespace

World::World(rclcpp::Node::SharedPtr n)
: node(std::move(n)), tasks(node->declare_parameter("max_tries", 3)), tf_buffer_(node->get_clock()),
  tf_listener_(tf_buffer_, node, false)
{
  const auto outline = node->declare_parameter("footprint", std::vector<double>{});
  for (size_t i = 0; i + 1 < outline.size(); i += 2) {
    footprint.push_back({outline[i], outline[i + 1]});
  }
  const auto views = node->declare_parameter("viewpoints", std::vector<double>{});
  for (size_t i = 0; i + 2 < views.size(); i += 3) {
    viewpoints.push_back({views[i], views[i + 1], views[i + 2]});
  }
  const auto latched = rclcpp::QoS(1).transient_local();
  events_ = node->create_publisher<std_msgs::msg::String>("/tidy/events", rclcpp::QoS(100).transient_local());
  objects_sub_ = node->create_subscription<vision_msgs::msg::Detection3DArray>(
    "/objects/map", latched, [this](const vision_msgs::msg::Detection3DArray & msg) {
      objects.clear();
      radii.clear();
      for (const auto & d : msg.detections) {
        objects.push_back({d.bbox.center.position.x, d.bbox.center.position.y});
        radii.push_back(0.5 * std::max(d.bbox.size.x, d.bbox.size.y));
      }
    });
  tray_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/tray/pose", latched, [this](const geometry_msgs::msg::PoseStamped & msg) {
      if (!tray) {
        tray.emplace();
        event("tray_found");
      }
      tray->pose = {msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation)};
    });
  costmap_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/global_costmap/costmap", latched, [this](const nav_msgs::msg::OccupancyGrid & msg) {
      costmap = Grid{static_cast<int>(msg.info.width), static_cast<int>(msg.info.height), msg.info.resolution,
        msg.info.origin.position.x, msg.info.origin.position.y, msg.data};
    });
}

std::optional<Pose2> World::robot() const
{
  try {
    const auto t = tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero).transform;
    return Pose2{t.translation.x, t.translation.y, yaw_of(t.rotation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void World::event(const std::string & what, const std::string & details)
{
  char stamp[32];
  std::snprintf(stamp, sizeof(stamp), "%.1f ", node->now().seconds());
  std_msgs::msg::String msg;
  msg.data = stamp + what + (details.empty() ? "" : " " + details);
  events_->publish(msg);
  RCLCPP_INFO(node->get_logger(), "%s %s", what.c_str(), details.c_str());
}

void register_nodes(BT::BehaviorTreeFactory & factory, const std::shared_ptr<World> & world)
{
  add<ChooseObject>(factory, "ChooseObject", world);
  add<TrayStandoff>(factory, "TrayStandoff", world);
  add<NextViewpoint>(factory, "NextViewpoint", world);
  add<Look>(factory, "Look", world);
  add<GoTo>(factory, "GoTo", world);
  add<Holding>(factory, "Holding", world);
  add<Pick>(factory, "Pick", world);
  add<Place>(factory, "Place", world);
}

}  // namespace jgb_rover_tidy
