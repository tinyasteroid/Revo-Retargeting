#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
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
  std::uint64_t sequence{0};
  std::uint64_t timestamp_monotonic_ns{0};
  std::vector<std::string> joint_names;
  std::vector<double> position_rad;
  std::string source;
  bool valid{true};
  bool stale{false};
  std::string config_hash;
};

std::uint64_t monotonic_time_ns();
std::string sha256_config_hash(const std::string & canonical_config);

bool validate_revo3_sim_target_v1(const Revo3SimTargetV1 & target, std::string * error);
std::string serialize_revo3_sim_target_v1(const Revo3SimTargetV1 & target);
bool parse_revo3_sim_target_v1(
  const std::string & packet,
  Revo3SimTargetV1 * target,
  std::string * error);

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

// Protocol-only receiver used by the Phase 4 loopback test and available to a
// later bridge.  It enforces a per-side/source owner lease and never returns a
// stale dynamic target.
class LatestSimTargetReceiver
{
public:
  explicit LatestSimTargetReceiver(
    std::vector<std::string> expected_joint_names,
    std::string expected_config_hash,
    std::uint64_t stale_timeout_ns = 250000000ULL);

  bool ingest(
    const std::string & packet,
    std::uint64_t received_monotonic_ns,
    std::string * error);
  std::optional<Revo3SimTargetV1> latest(std::uint64_t now_monotonic_ns) const;
  bool is_stale(std::uint64_t now_monotonic_ns) const;
  const std::string & owner_source() const;

private:
  bool expected_names_match(const std::vector<std::string> & names) const;

  std::vector<std::string> expected_joint_names_;
  std::string expected_config_hash_;
  std::uint64_t stale_timeout_ns_;
  std::optional<Revo3SimTargetV1> latest_target_;
  std::optional<std::uint64_t> last_received_monotonic_ns_;
  std::string owner_source_;
  std::unordered_map<std::string, std::uint64_t> last_sequence_by_source_;
  std::unordered_map<std::string, std::uint64_t> last_timestamp_by_source_;
};

}  // namespace manus_revo3_retarget
