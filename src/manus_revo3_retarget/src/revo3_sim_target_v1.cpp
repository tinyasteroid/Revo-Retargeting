#include "manus_revo3_retarget/revo3_sim_target_v1.hpp"

#include <arpa/inet.h>
#include <openssl/sha.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>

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

bool is_sha256_hash(const std::string & value)
{
  if (value.size() != 71 || value.rfind("sha256:", 0) != 0) {
    return false;
  }
  return std::all_of(value.begin() + 7, value.end(), [](unsigned char ch) {
    return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f');
  });
}

bool is_source_token(const std::string & source)
{
  return source == "manus" || source == "mediapipe";
}

bool same_name_set(const std::vector<std::string> & lhs, const std::vector<std::string> & rhs)
{
  return lhs.size() == rhs.size() &&
         std::set<std::string>(lhs.begin(), lhs.end()) == std::set<std::string>(rhs.begin(), rhs.end());
}

}  // namespace

std::uint64_t monotonic_time_ns()
{
  const auto count = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return count > 0 ? static_cast<std::uint64_t>(count) : 0ULL;
}

std::string sha256_config_hash(const std::string & canonical_config)
{
  std::array<unsigned char, SHA256_DIGEST_LENGTH> digest{};
  SHA256(
    reinterpret_cast<const unsigned char *>(canonical_config.data()), canonical_config.size(),
    digest.data());
  std::ostringstream output;
  output << "sha256:";
  for (const unsigned char byte : digest) {
    output << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte);
  }
  return output.str();
}

bool validate_revo3_sim_target_v1(const Revo3SimTargetV1 & target, std::string * error)
{
  if (target.schema_version != kRevo3SimTargetV1SchemaVersion) {
    set_error(error, "unsupported schema_version");
    return false;
  }
  if (target.sequence == 0) {
    set_error(error, "sequence must be positive");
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
    set_error(error, "source must be a non-empty lower-case token");
    return false;
  }
  if (target.valid == target.stale) {
    set_error(error, "exactly one of valid and stale must be true");
    return false;
  }
  if (!is_sha256_hash(target.config_hash)) {
    set_error(error, "config_hash must be sha256: followed by 64 lower-case hex characters");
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
    {"sequence", target.sequence},
    {"timestamp_monotonic_ns", target.timestamp_monotonic_ns},
    {"joint_names", target.joint_names},
    {"position_rad", target.position_rad},
    {"source", target.source},
    {"valid", target.valid},
    {"stale", target.stale},
    {"config_hash", target.config_hash},
  };
  return packet.dump();
}

bool parse_revo3_sim_target_v1(
  const std::string & packet,
  Revo3SimTargetV1 * target,
  std::string * error)
{
  if (target == nullptr) {
    set_error(error, "target output is null");
    return false;
  }
  try {
    std::set<std::string> parsed_keys;
    bool duplicate_key = false;
    const Json::parser_callback_t reject_duplicate_keys =
      [&parsed_keys, &duplicate_key](int, Json::parse_event_t event, Json & parsed) {
        if (event == Json::parse_event_t::key && !parsed_keys.insert(parsed.get<std::string>()).second) {
          duplicate_key = true;
        }
        return true;
      };
    const Json json = Json::parse(packet, reject_duplicate_keys);
    if (duplicate_key) {
      set_error(error, "packet contains a duplicate JSON key");
      return false;
    }
    static const std::array<std::string_view, 9> fields = {
      "schema_version", "sequence", "timestamp_monotonic_ns", "joint_names", "position_rad",
      "source", "valid", "stale", "config_hash",
    };
    if (!json.is_object() || json.size() != fields.size()) {
      set_error(error, "packet must contain exactly the nine V1 fields");
      return false;
    }
    for (const auto field : fields) {
      if (!json.contains(field)) {
        set_error(error, "packet is missing required V1 field " + std::string(field));
        return false;
      }
    }
    Revo3SimTargetV1 parsed;
    parsed.schema_version = json.at("schema_version").get<int>();
    parsed.sequence = json.at("sequence").get<std::uint64_t>();
    parsed.timestamp_monotonic_ns = json.at("timestamp_monotonic_ns").get<std::uint64_t>();
    parsed.joint_names = json.at("joint_names").get<std::vector<std::string>>();
    parsed.position_rad = json.at("position_rad").get<std::vector<double>>();
    parsed.source = json.at("source").get<std::string>();
    parsed.valid = json.at("valid").get<bool>();
    parsed.stale = json.at("stale").get<bool>();
    parsed.config_hash = json.at("config_hash").get<std::string>();
    if (!validate_revo3_sim_target_v1(parsed, error)) {
      return false;
    }
    *target = std::move(parsed);
    return true;
  } catch (const std::exception & exception) {
    set_error(error, std::string("invalid JSON V1 packet: ") + exception.what());
    return false;
  }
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
  std::string validation_error;
  if (!validate_revo3_sim_target_v1(target, &validation_error)) {
    set_error(error, "refusing invalid target: " + validation_error);
    return false;
  }
  const std::string packet = serialize_revo3_sim_target_v1(target);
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

LatestSimTargetReceiver::LatestSimTargetReceiver(
  std::vector<std::string> expected_joint_names,
  std::string expected_config_hash,
  std::uint64_t stale_timeout_ns)
: expected_joint_names_(std::move(expected_joint_names)),
  expected_config_hash_(std::move(expected_config_hash)),
  stale_timeout_ns_(stale_timeout_ns)
{
  if (!names_match_official_side(expected_joint_names_) || !is_sha256_hash(expected_config_hash_) ||
    stale_timeout_ns_ == 0)
  {
    throw std::invalid_argument(
            "receiver requires one complete official side, an expected sha256 config hash, and a positive stale timeout");
  }
}

bool LatestSimTargetReceiver::expected_names_match(const std::vector<std::string> & names) const
{
  return same_name_set(names, expected_joint_names_);
}

bool LatestSimTargetReceiver::ingest(
  const std::string & packet,
  std::uint64_t received_monotonic_ns,
  std::string * error)
{
  Revo3SimTargetV1 target;
  if (!parse_revo3_sim_target_v1(packet, &target, error)) {
    return false;
  }
  if (!expected_names_match(target.joint_names)) {
    set_error(error, "packet joint_names do not match the receiver side");
    return false;
  }
  if (target.config_hash != expected_config_hash_) {
    set_error(error, "packet config_hash does not match the receiver configuration");
    return false;
  }
  if (received_monotonic_ns < target.timestamp_monotonic_ns ||
    received_monotonic_ns - target.timestamp_monotonic_ns > stale_timeout_ns_)
  {
    set_error(error, "packet timestamp is future or stale at local receipt");
    return false;
  }
  const bool owner_active = !owner_source_.empty() && last_received_monotonic_ns_ &&
    received_monotonic_ns >= *last_received_monotonic_ns_ &&
    received_monotonic_ns - *last_received_monotonic_ns_ < stale_timeout_ns_;
  if (owner_active && target.source != owner_source_) {
    set_error(error, "another source owns this side until its 250ms lease expires");
    return false;
  }
  const auto previous_sequence = last_sequence_by_source_.find(target.source);
  if (previous_sequence != last_sequence_by_source_.end() && target.sequence <= previous_sequence->second) {
    set_error(error, "sequence did not increase for source");
    return false;
  }
  const auto previous_timestamp = last_timestamp_by_source_.find(target.source);
  if (previous_timestamp != last_timestamp_by_source_.end() &&
    target.timestamp_monotonic_ns <= previous_timestamp->second)
  {
    set_error(error, "timestamp did not increase for source");
    return false;
  }

  owner_source_ = target.source;
  last_sequence_by_source_[target.source] = target.sequence;
  last_timestamp_by_source_[target.source] = target.timestamp_monotonic_ns;
  last_received_monotonic_ns_ = received_monotonic_ns;
  if (target.stale) {
    latest_target_.reset();
  } else {
    latest_target_ = std::move(target);
  }
  return true;
}

std::optional<Revo3SimTargetV1> LatestSimTargetReceiver::latest(
  std::uint64_t now_monotonic_ns) const
{
  if (is_stale(now_monotonic_ns)) {
    return std::nullopt;
  }
  return latest_target_;
}

bool LatestSimTargetReceiver::is_stale(std::uint64_t now_monotonic_ns) const
{
  return !latest_target_ || !last_received_monotonic_ns_ ||
         now_monotonic_ns < *last_received_monotonic_ns_ ||
         now_monotonic_ns - *last_received_monotonic_ns_ >= stale_timeout_ns_;
}

const std::string & LatestSimTargetReceiver::owner_source() const
{
  return owner_source_;
}

}  // namespace manus_revo3_retarget
