#include "jgb_rover_hardware/feetech_bus.hpp"

#include <chrono>
#include <thread>

namespace jgb_rover_hardware
{

namespace
{
constexpr uint8_t kRead = 0x02, kWrite = 0x03, kSyncRead = 0x82, kSyncWrite = 0x83, kBroadcast = 0xFE;

int64_t now_ms()
{
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
}  // namespace

int sts::decode(uint8_t low, uint8_t high, int sign_bit)
{
  const int raw = low | (high << 8);
  const int magnitude = raw & ((1 << sign_bit) - 1);
  return (raw >> sign_bit) & 1 ? -magnitude : magnitude;
}

bool FeetechBus::send(uint8_t id, uint8_t instruction, const std::vector<uint8_t> & params)
{
  std::vector<uint8_t> p{0xFF, 0xFF, id, static_cast<uint8_t>(params.size() + 2), instruction};
  p.insert(p.end(), params.begin(), params.end());
  uint8_t sum = 0;
  for (std::size_t i = 2; i < p.size(); ++i) {
    sum = static_cast<uint8_t>(sum + p[i]);
  }
  p.push_back(static_cast<uint8_t>(~sum));
  port_.flush_input();      // drop a late answer to an earlier request
  if (!port_.write(p.data(), p.size())) {
    error_ = "write failed " + port_.error();
    return false;
  }
  return true;
}

bool FeetechBus::read_exact(uint8_t * buf, std::size_t n, int64_t deadline_ms)
{
  std::size_t got = 0;
  while (got < n) {
    const long r = port_.read(buf + got, n - got);
    if (r < 0) {
      return false;
    }
    got += static_cast<std::size_t>(r);
    if (got < n) {
      if (now_ms() > deadline_ms) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }
  return true;
}

bool FeetechBus::receive(uint8_t id, std::size_t length, std::vector<uint8_t> & params)
{
  const std::string who = "servo " + std::to_string(id) + ": ";
  const int64_t deadline = now_ms() + timeout_ms_;
  uint8_t b = 0;
  int ff = 0;
  while (ff < 2) {          // find the header
    if (!read_exact(&b, 1, deadline)) {
      error_ = who + "no answer" + (port_.is_open() ? "" : " (" + port_.error() + ")");
      return false;
    }
    ff = b == 0xFF ? ff + 1 : 0;
  }
  uint8_t head[3];          // id, length, status
  if (!read_exact(head, 3, deadline)) {
    error_ = who + "answer cut off";
    return false;
  }
  if (head[0] != id || head[1] != length + 2) {
    error_ = who + "unexpected answer";
    return false;
  }
  std::vector<uint8_t> rest(length + 1);
  if (!read_exact(rest.data(), rest.size(), deadline)) {
    error_ = who + "answer cut off";
    return false;
  }
  uint8_t sum = static_cast<uint8_t>(head[0] + head[1] + head[2]);
  for (std::size_t i = 0; i < length; ++i) {
    sum = static_cast<uint8_t>(sum + rest[i]);
  }
  if (static_cast<uint8_t>(~sum) != rest[length]) {
    error_ = who + "bad checksum";
    return false;
  }
  rest.pop_back();
  params = std::move(rest);
  return true;
}

bool FeetechBus::read(uint8_t id, uint8_t address, uint8_t length, std::vector<uint8_t> & out)
{
  return send(id, kRead, {address, length}) && receive(id, length, out);
}

bool FeetechBus::write(uint8_t id, uint8_t address, const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> p{address};
  p.insert(p.end(), data.begin(), data.end());
  std::vector<uint8_t> ack;
  return send(id, kWrite, p) && receive(id, 0, ack);
}

bool FeetechBus::sync_read(
  const std::vector<uint8_t> & ids, uint8_t address, uint8_t length,
  std::vector<std::vector<uint8_t>> & out)
{
  std::vector<uint8_t> p{address, length};
  p.insert(p.end(), ids.begin(), ids.end());
  if (!send(kBroadcast, kSyncRead, p)) {
    return false;
  }
  std::vector<std::vector<uint8_t>> answers(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    if (!receive(ids[i], length, answers[i])) {
      return false;
    }
  }
  out = std::move(answers);
  return true;
}

bool FeetechBus::sync_write(
  const std::vector<uint8_t> & ids, uint8_t address, const std::vector<std::vector<uint8_t>> & data)
{
  if (ids.empty() || ids.size() != data.size()) {
    error_ = "sync_write: ids and data do not match";
    return false;
  }
  std::vector<uint8_t> p{address, static_cast<uint8_t>(data[0].size())};
  for (std::size_t i = 0; i < ids.size(); ++i) {
    p.push_back(ids[i]);
    p.insert(p.end(), data[i].begin(), data[i].end());
  }
  return send(kBroadcast, kSyncWrite, p);
}

}  // namespace jgb_rover_hardware
