// ros2_control plugin for the real SO-101 arm: position command; position, velocity and effort state.
// "effort" is the servo's load as a fraction of its maximum torque (-1..1), not N m.
//
// Hardware parameters: serial_port, baud_rate, max_velocity, enable_torque (false = read only: move the arm by hand
// and watch /joint_states). Joint parameters: id, range_min, range_max, homing_offset (LeRobot calibration), lower,
// upper [rad], map_range_to_limits, torque_limit, rest. See urdf/ros2_control.xacro.
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "jgb_rover_hardware/so101_arm.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace jgb_rover_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class So101System : public hardware_interface::SystemInterface
{
public:
  ~So101System() override {close();}      // Ctrl-C: controller_manager does not deactivate the hardware

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    try {
      auto get = [](const auto & map, const std::string & key) {
          const auto it = map.find(key);
          if (it == map.end() || it->second.empty()) {
            throw std::invalid_argument("missing parameter '" + key + "'");
          }
          return it->second;
        };
      auto flag = [](const std::string & v) {return v == "true" || v == "True" || v == "1";};
      const auto & hw = info_.hardware_parameters;
      options_.port = get(hw, "serial_port");
      options_.baud = std::stoi(get(hw, "baud_rate"));
      options_.max_velocity = std::stod(get(hw, "max_velocity"));
      enable_torque_ = flag(get(hw, "enable_torque"));
      for (const auto & j : info_.joints) {
        const auto & p = j.parameters;
        ServoJoint s;
        s.name = j.name;
        s.id = static_cast<uint8_t>(std::stoi(get(p, "id")));
        s.range_min = std::stoi(get(p, "range_min"));
        s.range_max = std::stoi(get(p, "range_max"));
        s.homing_offset = std::stoi(get(p, "homing_offset"));
        s.lower = std::stod(get(p, "lower"));
        s.upper = std::stod(get(p, "upper"));
        s.map_range_to_limits = flag(get(p, "map_range_to_limits"));
        s.torque_limit = std::stoi(get(p, "torque_limit"));
        s.rest = std::stod(get(p, "rest"));
        if (s.range_max <= s.range_min || s.upper <= s.lower || s.torque_limit < 0 || s.torque_limit > 1000) {
          throw std::invalid_argument(j.name + ": bad range, limits or torque_limit");
        }
        joints_.push_back(s);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger_, "%s", e.what());
      return CallbackReturn::ERROR;
    }
    position_.assign(joints_.size(), 0.0);
    velocity_ = effort_ = command_ = position_;
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> s;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      s.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &position_[i]);
      s.emplace_back(joints_[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
      s.emplace_back(joints_[i].name, hardware_interface::HW_IF_EFFORT, &effort_[i]);
    }
    return s;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> c;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      c.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &command_[i]);
    }
    return c;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    arm_ = std::make_unique<So101Arm>(options_, joints_, [this](So101Arm::Level level, const std::string & msg) {
          switch (level) {
            case So101Arm::Level::Info: RCLCPP_INFO(logger_, "%s", msg.c_str()); break;
            case So101Arm::Level::Warn: RCLCPP_WARN(logger_, "%s", msg.c_str()); break;
            case So101Arm::Level::Error: RCLCPP_ERROR(logger_, "%s", msg.c_str()); break;
          }
        });
    if (!arm_->connect()) {
      arm_.reset();
      return CallbackReturn::ERROR;
    }
    copy_state();
    command_ = position_;
    RCLCPP_INFO(logger_, "SO-101 found on %s, calibration matches", options_.port.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (enable_torque_ && !arm_->hold()) {
      return CallbackReturn::ERROR;
    }
    copy_state();
    command_ = position_;
    RCLCPP_INFO(logger_, enable_torque_ ? "torque on, holding the present pose" : "read only, torque untouched");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    if (arm_) {
      arm_->release();       // keeps holding (and says so) when the arm is not at rest
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override {return close();}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override {return close();}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override {return close();}

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!arm_) {
      return return_type::ERROR;
    }
    if (!arm_->fresh()) {
      RCLCPP_ERROR_THROTTLE(logger_, clock_, 2000, "no answer from the arm's servos");
      return return_type::ERROR;
    }
    copy_state();
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!arm_) {
      return return_type::ERROR;
    }
    if (arm_->holding()) {
      arm_->set_goal(command_);
    }
    return return_type::OK;
  }

private:
  void copy_state()
  {
    const auto s = arm_->state();
    for (std::size_t i = 0; i < s.size(); ++i) {
      position_[i] = s[i].position;
      velocity_[i] = s[i].velocity;
      effort_[i] = s[i].load;
    }
  }

  CallbackReturn close()
  {
    if (arm_) {
      if (arm_->fresh()) {
        arm_->release();
      }
      arm_.reset();
    }
    return CallbackReturn::SUCCESS;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("So101System")};
  rclcpp::Clock clock_{RCL_STEADY_TIME};
  So101Arm::Options options_;
  std::vector<ServoJoint> joints_;
  bool enable_torque_{false};
  std::unique_ptr<So101Arm> arm_;
  std::vector<double> position_, velocity_, effort_, command_;
};

}  // namespace jgb_rover_hardware

PLUGINLIB_EXPORT_CLASS(jgb_rover_hardware::So101System, hardware_interface::SystemInterface)
