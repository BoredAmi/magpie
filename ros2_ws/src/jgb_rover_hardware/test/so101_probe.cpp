// Drives So101Arm from the command line, for test/test_so101_arm.py.
//   so101_probe PORT name:id:min:max:offset:lower:upper:map:torque:rest ... -- COMMAND...
// Commands: read | hold | goal q1,q2,.. | wait SECONDS | release. Each prints one line; exit code 1 when one fails.
#include <chrono>
#include <cstdio>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "jgb_rover_hardware/so101_arm.hpp"

using namespace jgb_rover_hardware;

static std::vector<std::string> split(const std::string & s, char sep)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  for (std::string part; std::getline(ss, part, sep); ) {
    out.push_back(part);
  }
  return out;
}

int main(int argc, char ** argv)
{
  So101Arm::Options o;
  o.port = argv[1];
  std::vector<ServoJoint> joints;
  int i = 2;
  for (; i < argc && std::string(argv[i]) != "--"; ++i) {
    const auto f = split(argv[i], ':');
    ServoJoint j;
    j.name = f.at(0);
    j.id = static_cast<uint8_t>(std::stoi(f.at(1)));
    j.range_min = std::stoi(f.at(2));
    j.range_max = std::stoi(f.at(3));
    j.homing_offset = std::stoi(f.at(4));
    j.lower = std::stod(f.at(5));
    j.upper = std::stod(f.at(6));
    j.map_range_to_limits = f.at(7) == "1";
    j.torque_limit = std::stoi(f.at(8));
    j.rest = std::stod(f.at(9));
    joints.push_back(j);
  }
  So101Arm arm(o, joints, [](So101Arm::Level l, const std::string & m) {
      std::printf("log %d %s\n", static_cast<int>(l), m.c_str());
    });
  if (!arm.connect()) {
    std::printf("connect failed\n");
    return 1;
  }
  bool ok = true;
  for (++i; i < argc; ++i) {
    const std::string c = argv[i];
    if (c == "hold") {
      ok = arm.hold() && ok;
    } else if (c == "release") {
      std::printf("release %d\n", arm.release());
    } else if (c == "wait") {
      std::this_thread::sleep_for(std::chrono::duration<double>(std::stod(argv[++i])));
    } else if (c == "goal") {
      std::vector<double> q;
      for (const auto & v : split(argv[++i], ',')) {
        q.push_back(std::stod(v));
      }
      arm.set_goal(q);
    } else if (c == "read") {
      std::printf("state");
      for (const auto & s : arm.state()) {
        std::printf(" %.5f,%.5f,%.3f,%.1f,%d", s.position, s.velocity, s.load, s.voltage, s.temperature);
      }
      std::printf("\nfresh %d cycles %lu failures %lu\n", arm.fresh(), arm.cycles(), arm.failures());
    }
    std::fflush(stdout);
  }
  return ok ? 0 : 1;
}
