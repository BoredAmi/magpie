// Feetech STS / SMS serial bus protocol (half duplex, one master): just the packets the SO-101 arm needs.
//   request:  FF FF id len instruction params... checksum      len = params + 2
//   response: FF FF id len status      params... checksum      checksum = ~(sum of id..params)
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "jgb_rover_hardware/serial_port.hpp"

namespace jgb_rover_hardware
{

namespace sts
{
// STS3215 control table (address)
constexpr uint8_t kMinPositionLimit = 9;    // 2 bytes, EPROM
constexpr uint8_t kMaxPositionLimit = 11;   // 2 bytes, EPROM
constexpr uint8_t kHomingOffset = 31;       // 2 bytes, EPROM, sign in bit 11
constexpr uint8_t kOperatingMode = 33;      // 1 byte, EPROM, 0 = position
constexpr uint8_t kTorqueEnable = 40;
constexpr uint8_t kGoalPosition = 42;       // 2 bytes, sign in bit 15
constexpr uint8_t kTorqueLimit = 48;        // 2 bytes, RAM, 0.1 %
constexpr uint8_t kPresentPosition = 56;    // position 2, velocity 2, load 2, voltage 1, temperature 1

int decode(uint8_t low, uint8_t high, int sign_bit);
}  // namespace sts

class FeetechBus
{
public:
  bool open(const std::string & device, int baud = 1000000) {return port_.open(device, baud);}
  void close() {port_.close();}
  bool is_open() const {return port_.is_open();}
  const std::string & error() const {return error_;}

  // All calls return false on a timeout, a bad checksum or a wrong answer; error() says which servo.
  bool read(uint8_t id, uint8_t address, uint8_t length, std::vector<uint8_t> & out);
  bool write(uint8_t id, uint8_t address, const std::vector<uint8_t> & data);
  // One request, one answer per servo (in the order of ids).
  bool sync_read(
    const std::vector<uint8_t> & ids, uint8_t address, uint8_t length,
    std::vector<std::vector<uint8_t>> & out);
  // No answer; every servo acts on the same packet.
  bool sync_write(
    const std::vector<uint8_t> & ids, uint8_t address, const std::vector<std::vector<uint8_t>> & data);

  void set_timeout_ms(int ms) {timeout_ms_ = ms;}

private:
  bool send(uint8_t id, uint8_t instruction, const std::vector<uint8_t> & params);
  bool receive(uint8_t id, std::size_t length, std::vector<uint8_t> & params);
  bool read_exact(uint8_t * buf, std::size_t n, int64_t deadline_ms);

  SerialPort port_;
  std::string error_;
  int timeout_ms_{20};
};

}  // namespace jgb_rover_hardware
