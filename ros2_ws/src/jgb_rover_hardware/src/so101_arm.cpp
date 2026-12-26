#include "jgb_rover_hardware/so101_arm.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace jgb_rover_hardware
{

namespace
{
constexpr double kTickRad = 2.0 * M_PI / 4096.0;

std::vector<uint8_t> word(int v) {return {static_cast<uint8_t>(v & 0xFF), static_cast<uint8_t>((v >> 8) & 0xFF)};}
}  // namespace

double ServoJoint::rad_per_tick() const
{
  return map_range_to_limits ? (upper - lower) / (range_max - range_min) : kTickRad;
}

double ServoJoint::to_rad(int ticks) const
{
  return map_range_to_limits ? lower + (ticks - range_min) * rad_per_tick() :
         (ticks - 0.5 * (range_min + range_max)) * kTickRad;
}

double ServoJoint::clamp(double rad) const
{
  return std::clamp(rad, std::max(lower, to_rad(range_min)), std::min(upper, to_rad(range_max)));
}

int ServoJoint::to_ticks(double rad) const
{
  const double r = clamp(rad);
  const double t = map_range_to_limits ? range_min + (r - lower) / rad_per_tick() :
    0.5 * (range_min + range_max) + r / kTickRad;
  return std::clamp(static_cast<int>(std::lround(t)), range_min, range_max);
}

So101Arm::So101Arm(Options options, std::vector<ServoJoint> joints, Log log)
: options_(std::move(options)), joints_(std::move(joints)), log_(std::move(log))
{
  for (const auto & j : joints_) {
    ids_.push_back(j.id);
  }
  state_.resize(joints_.size());
}

So101Arm::~So101Arm() {disconnect();}

bool So101Arm::connect()
{
  disconnect();
  if (!bus_.open(options_.port, options_.baud)) {
    log_(Level::Error, "cannot open the arm's servo bus on " + options_.port);
    return false;
  }
  bool ok = true;
  for (const auto & j : joints_) {
    std::vector<uint8_t> limits, offset, mode;
    bool answered = false;
    for (int attempt = 0; attempt < 3 && !answered; ++attempt) {
      answered = bus_.read(j.id, sts::kMinPositionLimit, 4, limits) &&
        bus_.read(j.id, sts::kHomingOffset, 2, offset) && bus_.read(j.id, sts::kOperatingMode, 1, mode);
    }
    if (!answered) {
      log_(Level::Error, j.name + ": " + bus_.error() + " (arm powered? right port?)");
      ok = false;
      continue;
    }
    const int lo = limits[0] | (limits[1] << 8), hi = limits[2] | (limits[3] << 8);
    const int off = sts::decode(offset[0], offset[1], 11);
    if (lo != j.range_min || hi != j.range_max || off != j.homing_offset) {
      log_(Level::Error, j.name + ": the servo's calibration (offset " + std::to_string(off) + ", range " +
        std::to_string(lo) + ".." + std::to_string(hi) + ") is not the one in the calibration file (offset " +
        std::to_string(j.homing_offset) + ", range " + std::to_string(j.range_min) + ".." +
        std::to_string(j.range_max) + "). Connect once with LeRobot to write it, or recalibrate.");
      ok = false;
    }
    if (mode[0] != 0) {
      log_(Level::Error, j.name + ": servo is not in position mode");
      ok = false;
    }
  }
  std::vector<ServoState> s;
  if (ok && !read_once(s) && !read_once(s)) {
    log_(Level::Error, "cannot read the arm's pose: " + bus_.error());
    ok = false;
  }
  if (!ok) {
    bus_.close();
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = s;
    last_ok_ = Clock::now();
  }
  start_thread();
  return true;
}

bool So101Arm::read_once(std::vector<ServoState> & out, std::vector<int> * ticks)
{
  std::vector<std::vector<uint8_t>> data;
  if (!bus_.sync_read(ids_, sts::kPresentPosition, 8, data)) {
    return false;
  }
  out.resize(joints_.size());
  if (ticks) {
    ticks->resize(joints_.size());
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto & d = data[i];
    const int t = sts::decode(d[0], d[1], 15);
    out[i].position = joints_[i].to_rad(t);
    out[i].velocity = sts::decode(d[2], d[3], 15) * joints_[i].rad_per_tick();
    out[i].load = sts::decode(d[4], d[5], 10) / 1000.0;
    out[i].voltage = d[6] / 10.0;
    out[i].temperature = d[7];
    if (ticks) {
      (*ticks)[i] = t;
    }
  }
  return true;
}

bool So101Arm::write_checked(uint8_t id, uint8_t address, const std::vector<uint8_t> & data, const char * what)
{
  for (int attempt = 0; attempt < 3; ++attempt) {
    std::vector<uint8_t> back;
    if (bus_.write(id, address, data) && bus_.read(id, address, static_cast<uint8_t>(data.size()), back) &&
      back == data)
    {
      return true;
    }
  }
  log_(Level::Error, "servo " + std::to_string(id) + ": setting " + what + " failed. " + bus_.error());
  return false;
}

bool So101Arm::hold()
{
  if (!bus_.is_open()) {
    return false;
  }
  if (holding_) {
    return true;
  }
  stop_thread();
  std::vector<ServoState> s;
  std::vector<int> ticks;
  bool ok = read_once(s, &ticks) || read_once(s, &ticks);
  for (std::size_t i = 0; ok && i < joints_.size(); ++i) {
    // the exact present tick, not a clamped one: torque must not move anything
    ok = write_checked(ids_[i], sts::kGoalPosition, word(std::clamp(ticks[i], 0, 4095)), "the goal position") &&
      write_checked(ids_[i], sts::kTorqueLimit, word(joints_[i].torque_limit), "the torque limit");
  }
  std::size_t on = 0;
  for (; ok && on < joints_.size(); ++on) {
    ok = write_checked(ids_[on], sts::kTorqueEnable, {1}, "torque on");
  }
  if (ok) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = s;
    last_ok_ = Clock::now();
    goal_.clear();
    sent_.clear();
    for (const auto & q : s) {
      goal_.push_back(q.position);
      sent_.push_back(q.position);
    }
    start_ = goal_;
    holding_ = true;
  } else {
    log_(Level::Error, "the arm was not switched on");
    for (std::size_t i = 0; i < joints_.size() && on > 0; ++i) {
      bus_.write(ids_[i], sts::kTorqueEnable, {0});
    }
  }
  start_thread();
  return ok;
}

bool So101Arm::release(bool force)
{
  if (!holding_) {
    return true;
  }
  const auto s = state();
  for (std::size_t i = 0; !force && i < joints_.size(); ++i) {
    if (!joints_[i].map_range_to_limits && std::abs(s[i].position - joints_[i].rest) > options_.rest_tolerance) {
      log_(Level::Warn, joints_[i].name + " is away from the rest pose: the arm KEEPS HOLDING so it does not fall. "
        "Support it and cut its power, or move it to the rest pose first.");
      return false;
    }
  }
  stop_thread();
  holding_ = false;
  bool ok = true;
  for (uint8_t id : ids_) {
    ok = write_checked(id, sts::kTorqueEnable, {0}, "torque off") && ok;
  }
  start_thread();
  return ok;
}

void So101Arm::disconnect()
{
  stop_thread();
  bus_.close();
  holding_ = false;
}

void So101Arm::set_goal(const std::vector<double> & rad)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (rad.size() != goal_.size()) {
    return;
  }
  for (std::size_t i = 0; i < rad.size(); ++i) {
    if (std::isfinite(rad[i])) {
      goal_[i] = rad[i];
    }
  }
}

std::vector<ServoState> So101Arm::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

bool So101Arm::fresh() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return std::chrono::duration<double>(Clock::now() - last_ok_).count() < options_.stale_after_s;
}

void So101Arm::start_thread()
{
  running_ = true;
  thread_ = std::thread([this] {loop();});
}

void So101Arm::stop_thread()
{
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
}

void So101Arm::loop()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / options_.rate_hz));
  auto next = Clock::now(), last = next, last_warning = next - std::chrono::hours(1);
  while (running_) {
    std::vector<ServoState> s;
    const bool ok = read_once(s);
    const auto now = Clock::now();
    ++cycles_;
    std::vector<double> goal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (ok) {
        state_ = s;
        last_ok_ = now;
      }
      goal = goal_;
    }
    if (!ok) {
      ++failures_;
    }
    if (now - last_warning > std::chrono::seconds(5)) {
      for (std::size_t i = 0; ok && i < s.size(); ++i) {
        if (s[i].temperature > options_.max_temperature) {
          log_(Level::Warn, joints_[i].name + " is hot: " + std::to_string(s[i].temperature) + " deg C");
          last_warning = now;
        }
      }
    }
    // no new goals while the bus is silent: the servos keep the last one
    if (ok && holding_) {
      const double step = options_.max_velocity * std::min(std::chrono::duration<double>(now - last).count(), 0.05);
      std::vector<std::vector<uint8_t>> data;
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        const double want = std::abs(goal[i] - start_[i]) < 1e-6 ? start_[i] : joints_[i].clamp(goal[i]);
        sent_[i] += std::clamp(want - sent_[i], -step, step);
        // sent_ may still be outside the limits (hand-placed arm walking back in): to_ticks() would clamp = jump
        const double unclamped = joints_[i].map_range_to_limits ?
          joints_[i].range_min + (sent_[i] - joints_[i].lower) / joints_[i].rad_per_tick() :
          0.5 * (joints_[i].range_min + joints_[i].range_max) + sent_[i] / joints_[i].rad_per_tick();
        data.push_back(word(std::clamp(static_cast<int>(std::lround(unclamped)), 0, 4095)));
      }
      bus_.sync_write(ids_, sts::kGoalPosition, data);
    }
    last = now;
    next = std::max(next + period, Clock::now());
    std::this_thread::sleep_until(next);
  }
}

}  // namespace jgb_rover_hardware
