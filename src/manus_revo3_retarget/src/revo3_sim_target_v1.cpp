#include "manus_revo3_retarget/revo3_sim_target_v1.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "manus_revo3_retarget/retarget_common.hpp"

namespace manus_revo3_retarget
{

namespace
{

using Json = nlohmann::json;

void set_error(std::string * error, const std::string & value)
{
  if (error != nullptr) {
    *error = value;
  }
}

bool names_match_official_side(const std::vector<std::string> & names)
{
  if (names.size() != kJointCount) {
    return false;
  }
  std::string side;
  for (const auto & name : names) {
    if (name.rfind("left_", 0) == 0) {
      if (side.empty()) {
        side = "left";
      } else if (side != "left") {
        return false;
      }
    } else if (name.rfind("right_", 0) == 0) {
      if (side.empty()) {
        side = "right";
      } else if (side != "right") {
        return false;
      }
    } else {
      return false;
    }
  }
  if (side.empty()) {
    return false;
  }
  const auto expected = joint_names(side);
  return std::set<std::string>(names.begin(), names.end()) ==
         std::set<std::string>(expected.begin(), expected.end());
}

bool is_source_token(const std::string & source)
{
  return source == "manus" || source == "mediapipe";
}

}  // namespace

std::uint64_t monotonic_time_ns()
{
  const auto count = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return count > 0 ? static_cast<std::uint64_t>(count) : 0ULL;
}

bool validate_revo3_sim_target_v1(const Revo3SimTargetV1 & target, std::string * error)
{
  if (target.schema_version != kRevo3SimTargetV1SchemaVersion) {
    set_error(error, "unsupported schema_version");
    return false;
  }
  if (target.timestamp_monotonic_ns == 0) {
    set_error(error, "timestamp_monotonic_ns must be positive");
    return false;
  }
  if (!names_match_official_side(target.joint_names)) {
    set_error(error, "joint_names must be one complete official Revo3 side without duplicates");
    return false;
  }
  if (target.position_rad.size() != kJointCount) {
    set_error(error, "position_rad must contain exactly 21 values");
    return false;
  }
  if (!std::all_of(target.position_rad.begin(), target.position_rad.end(), [](double value) {
        return std::isfinite(value);
      }))
  {
    set_error(error, "position_rad contains a non-finite value");
    return false;
  }
  if (!is_source_token(target.source)) {
    set_error(error, "source must be manus or mediapipe");
    return false;
  }
  return true;
}

std::string serialize_revo3_sim_target_v1(const Revo3SimTargetV1 & target)
{
  std::string error;
  if (!validate_revo3_sim_target_v1(target, &error)) {
    throw std::invalid_argument("invalid Revo3SimTargetV1: " + error);
  }
  Json packet = {
    {"schema_version", target.schema_version},
    {"timestamp_monotonic_ns", target.timestamp_monotonic_ns},
    {"joint_names", target.joint_names},
    {"position_rad", target.position_rad},
    {"source", target.source},
  };
  return packet.dump();
}

UdpSimTargetSender::UdpSimTargetSender(const std::string & host, std::uint16_t port)
{
  if (host != "127.0.0.1" || port == 0) {
    throw std::invalid_argument("Revo3SimTargetV1 sender requires 127.0.0.1 and a non-zero UDP port");
  }
  socket_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (socket_ < 0) {
    throw std::runtime_error("failed to create Revo3SimTargetV1 UDP socket: " + std::string(std::strerror(errno)));
  }
  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_port = htons(port);
  if (::inet_pton(AF_INET, host.c_str(), &destination.sin_addr) != 1) {
    ::close(socket_);
    socket_ = -1;
    throw std::invalid_argument("invalid Revo3SimTargetV1 UDP destination");
  }
  static_assert(sizeof(destination) <= sizeof(destination_storage_));
  std::memcpy(destination_storage_.data(), &destination, sizeof(destination));
}

UdpSimTargetSender::~UdpSimTargetSender()
{
  if (socket_ >= 0) {
    ::close(socket_);
  }
}

bool UdpSimTargetSender::send(const Revo3SimTargetV1 & target, std::string * error) const
{
  std::string packet;
  try {
    packet = serialize_revo3_sim_target_v1(target);
  } catch (const std::invalid_argument & exception) {
    set_error(error, exception.what());
    return false;
  }
  sockaddr_in destination{};
  std::memcpy(&destination, destination_storage_.data(), sizeof(destination));
  const ssize_t sent = ::sendto(
    socket_, packet.data(), packet.size(), 0,
    reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
  if (sent < 0 || static_cast<std::size_t>(sent) != packet.size()) {
    set_error(error, "sendto failed: " + std::string(std::strerror(errno)));
    return false;
  }
  return true;
}

}  // namespace manus_revo3_retarget
