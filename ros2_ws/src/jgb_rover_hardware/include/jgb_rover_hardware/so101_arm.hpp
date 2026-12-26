// The real SO-101 arm (6 x Feetech STS3215) without ROS: calibration, limits, safe start, and a thread that owns
// the servo bus, so a slow or silent bus never delays the wheels' control loop.
//
// Safety rules:
//   - never writes the servos' EPROM; refuses to start when their calibration differs from the given one
//   - torque goes on only after the goal of every servo is set to its present position (no jump)
//   - goals are kept inside the calibrated range and the joint limits, and move at most max_velocity;
//     an arm that starts outside them stays put until the first real command
#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "jgb_rover_hardware/feetech_bus.hpp"

namespace jgb_rover_hardware
{

struct ServoJoint
{
  std::string name;
  uint8_t id{0};
  int range_min{0}, range_max{4095}, homing_offset{0};   // LeRobot calibration [ticks]
  double lower{-3.1}, upper{3.1};                         // joint limits [rad]
  // false: 0 rad is the middle of the calibrated range (LeRobot's convention, matches so101_new_calib.urdf).
  // true (gripper): range_min is `lower`, range_max is `upper`.
  bool map_range_to_limits{false};
  int torque_limit{1000};                                 // 0.1 % of the servo's maximum
  double rest{0.0};                                       // rad, the pose in which torque may be switched off

  double to_rad(int ticks) const;
  int to_ticks(double rad) const;      // clamped to limits and calibrated range
  double clamp(double rad) const;
  double rad_per_tick() const;
};

struct ServoState
{
  double position{0.0};      // rad
  double velocity{0.0};      // rad/s
  double load{0.0};          // fraction of the maximum torque, signed
  double voltage{0.0};       // V
  int temperature{0};        // deg C
};

class So101Arm
{
public:
  enum class Level {Info, Warn, Error};
  using Log = std::function<void(Level, const std::string &)>;
  struct Options
  {
    std::string port{"/dev/ttyACM0"};
    int baud{1000000};
    double rate_hz{100.0};
    double max_velocity{2.4};        // rad/s
    double stale_after_s{0.5};
    double rest_tolerance{0.2};      // rad
    int max_temperature{65};         // deg C, warning only (the servo protects itself)
  };

  So101Arm(Options options, std::vector<ServoJoint> joints, Log log);
  ~So101Arm();

  bool connect();                    // open, find all servos, compare calibration, read the pose. No torque change.
  bool hold();                       // torque on at the present pose
  // Torque off if every arm joint is within rest_tolerance of `rest` (or always when force); otherwise keep holding.
  bool release(bool force = false);
  void disconnect();                 // stops the thread; the torque stays as it is

  void set_goal(const std::vector<double> & rad);
  std::vector<ServoState> state() const;
  bool fresh() const;                // a complete answer within stale_after_s
  bool holding() const {return holding_;}
  uint64_t cycles() const {return cycles_;}
  uint64_t failures() const {return failures_;}

private:
  using Clock = std::chrono::steady_clock;
  bool read_once(std::vector<ServoState> & out, std::vector<int> * ticks = nullptr);
  bool write_checked(uint8_t id, uint8_t address, const std::vector<uint8_t> & data, const char * what);
  void start_thread();
  void stop_thread();
  void loop();

  Options options_;
  std::vector<ServoJoint> joints_;
  std::vector<uint8_t> ids_;
  Log log_;
  FeetechBus bus_;

  mutable std::mutex mutex_;         // state_, goal_, last_ok_
  std::vector<ServoState> state_;
  std::vector<double> goal_;
  Clock::time_point last_ok_{};
  std::vector<double> sent_;         // thread only: rate-limited goal
  std::vector<double> start_;        // thread only: pose at torque on, kept until a different goal comes

  std::thread thread_;
  std::atomic<bool> running_{false}, holding_{false};
  std::atomic<uint64_t> cycles_{0}, failures_{0};
};

}  // namespace jgb_rover_hardware
