#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace manus_revo3_retarget
{

constexpr int kRevo3SimTargetV1SchemaVersion = 1;

// Deliberately ROS-free wire representation for the loopback bridge.  The
// timestamp uses CLOCK_MONOTONIC-compatible steady-clock nanoseconds, so a
// receiver on the same host can calculate target age without ROS clock time.
struct Revo3SimTargetV1
{
  int schema_version{kRevo3SimTargetV1SchemaVersion};
  std::uint64_t timestamp_monotonic_ns{0};
  std::vector<std::string> joint_names;
  std::vector<double> position_rad;
  std::string source;
};

std::uint64_t monotonic_time_ns();

bool validate_revo3_sim_target_v1(const Revo3SimTargetV1 & target, std::string * error);
std::string serialize_revo3_sim_target_v1(const Revo3SimTargetV1 & target);

// Sender is intentionally restricted to a local loopback address.  It has no
// ROS dependency and cannot connect the retarget process to hand hardware.
class UdpSimTargetSender
{
public:
  UdpSimTargetSender(const std::string & host, std::uint16_t port);
  ~UdpSimTargetSender();

  UdpSimTargetSender(const UdpSimTargetSender &) = delete;
  UdpSimTargetSender & operator=(const UdpSimTargetSender &) = delete;

  bool send(const Revo3SimTargetV1 & target, std::string * error) const;

private:
  int socket_{-1};
  std::array<unsigned char, 16> destination_storage_{};
};

}  // namespace manus_revo3_retarget
