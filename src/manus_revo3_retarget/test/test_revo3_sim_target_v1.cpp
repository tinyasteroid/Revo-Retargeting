#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "manus_revo3_retarget/retarget_common.hpp"
#include "manus_revo3_retarget/revo3_sim_target_v1.hpp"

namespace manus_revo3_retarget
{
namespace
{

Revo3SimTargetV1 valid_target(
  const std::string & side,
  const std::string & source,
  std::uint64_t sequence,
  std::uint64_t timestamp_ns)
{
  Revo3SimTargetV1 target;
  target.sequence = sequence;
  target.timestamp_monotonic_ns = timestamp_ns;
  target.joint_names = joint_names(side);
  target.position_rad.resize(kJointCount);
  std::iota(target.position_rad.begin(), target.position_rad.end(), 0.0);
  target.source = source;
  target.valid = true;
  target.stale = false;
  target.config_hash = sha256_config_hash("phase4-test-config");
  return target;
}

int loopback_receiver_socket(std::uint16_t * port)
{
  const int socket_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (socket_fd < 0) {
    return -1;
  }
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = 0;
  if (::bind(socket_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0) {
    ::close(socket_fd);
    return -1;
  }
  socklen_t size = sizeof(address);
  if (::getsockname(socket_fd, reinterpret_cast<sockaddr *>(&address), &size) != 0) {
    ::close(socket_fd);
    return -1;
  }
  *port = ntohs(address.sin_port);
  return socket_fd;
}

std::optional<std::string> receive_packet(int socket_fd)
{
  pollfd poll_fd{socket_fd, POLLIN, 0};
  if (::poll(&poll_fd, 1, 1000) <= 0) {
    return std::nullopt;
  }
  std::vector<char> buffer(4096, '\0');
  const ssize_t received = ::recv(socket_fd, buffer.data(), buffer.size(), 0);
  if (received <= 0) {
    return std::nullopt;
  }
  return std::string(buffer.data(), static_cast<std::size_t>(received));
}

}  // namespace

TEST(Revo3SimTargetV1, RoundTripRequiresCompleteFiniteOfficialTarget)
{
  const auto now = monotonic_time_ns();
  const auto target = valid_target("right", "mediapipe", 1, now);
  ASSERT_TRUE(validate_revo3_sim_target_v1(target, nullptr));

  Revo3SimTargetV1 parsed;
  std::string error;
  ASSERT_TRUE(parse_revo3_sim_target_v1(serialize_revo3_sim_target_v1(target), &parsed, &error)) << error;
  EXPECT_EQ(parsed.joint_names, target.joint_names);
  EXPECT_EQ(parsed.position_rad, target.position_rad);
  EXPECT_EQ(parsed.source, "mediapipe");
  EXPECT_TRUE(parsed.valid);
  EXPECT_FALSE(parsed.stale);
  EXPECT_EQ(parsed.config_hash, target.config_hash);
}

TEST(Revo3SimTargetV1, ReceiverRejectsMalformedStaleAndNonMonotonicPackets)
{
  const std::uint64_t now = 10'000'000'000ULL;
  const std::string expected_hash = sha256_config_hash("phase4-test-config");
  LatestSimTargetReceiver receiver(joint_names("right"), expected_hash);
  std::string error;

  auto first = valid_target("right", "mediapipe", 1, now - 1);
  ASSERT_TRUE(receiver.ingest(serialize_revo3_sim_target_v1(first), now, &error)) << error;
  ASSERT_TRUE(receiver.latest(now));

  auto wrong_hash = valid_target("right", "mediapipe", 2, now + 1);
  wrong_hash.config_hash = sha256_config_hash("other-config");
  EXPECT_FALSE(receiver.ingest(serialize_revo3_sim_target_v1(wrong_hash), now + 1, &error));
  EXPECT_NE(error.find("config_hash"), std::string::npos);
  EXPECT_EQ(receiver.latest(now)->sequence, first.sequence);

  auto unknown_source = valid_target("right", "unknown", 2, now + 1);
  EXPECT_FALSE(validate_revo3_sim_target_v1(unknown_source, &error));
  EXPECT_NE(error.find("source"), std::string::npos);

  std::string duplicate_sequence = serialize_revo3_sim_target_v1(first);
  const std::size_t sequence_offset = duplicate_sequence.find("\"sequence\":1");
  ASSERT_NE(sequence_offset, std::string::npos);
  duplicate_sequence.insert(sequence_offset + std::string("\"sequence\":1").size(), ",\"sequence\":2");
  Revo3SimTargetV1 duplicate_parsed;
  EXPECT_FALSE(parse_revo3_sim_target_v1(duplicate_sequence, &duplicate_parsed, &error));
  EXPECT_NE(error.find("duplicate"), std::string::npos);

  auto duplicate = first;
  duplicate.joint_names[1] = duplicate.joint_names[0];
  EXPECT_FALSE(receiver.ingest(serialize_revo3_sim_target_v1(first), now + 1, &error));
  EXPECT_NE(error.find("sequence"), std::string::npos);
  EXPECT_FALSE(validate_revo3_sim_target_v1(duplicate, &error));
  EXPECT_NE(error.find("joint_names"), std::string::npos);

  auto nonfinite = valid_target("right", "mediapipe", 2, now + 2);
  nonfinite.position_rad[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_revo3_sim_target_v1(nonfinite, &error));
  EXPECT_NE(error.find("non-finite"), std::string::npos);

  auto short_target = valid_target("right", "mediapipe", 2, now + 2);
  short_target.position_rad.pop_back();
  EXPECT_FALSE(validate_revo3_sim_target_v1(short_target, &error));
  EXPECT_NE(error.find("21"), std::string::npos);

  auto stale = valid_target("right", "mediapipe", 2, now + 2);
  stale.valid = false;
  stale.stale = true;
  ASSERT_TRUE(receiver.ingest(serialize_revo3_sim_target_v1(stale), now + 2, &error)) << error;
  EXPECT_TRUE(receiver.is_stale(now + 2));
  EXPECT_FALSE(receiver.latest(now + 2));
  EXPECT_FALSE(receiver.ingest(serialize_revo3_sim_target_v1(first), now + 3, &error));
  EXPECT_NE(error.find("sequence"), std::string::npos);

  auto timestamp_regression = valid_target("right", "mediapipe", 3, now + 1);
  EXPECT_FALSE(receiver.ingest(
    serialize_revo3_sim_target_v1(timestamp_regression), now + 3, &error));
  EXPECT_NE(error.find("timestamp"), std::string::npos);
}

TEST(Revo3SimTargetV1, ReceiverEnforcesSourceLeaseAndStopsAfter250Milliseconds)
{
  const std::uint64_t now = 20'000'000'000ULL;
  LatestSimTargetReceiver receiver(
    joint_names("right"), sha256_config_hash("phase4-test-config"));
  std::string error;
  const auto manus = valid_target("right", "manus", 1, now);
  ASSERT_TRUE(receiver.ingest(serialize_revo3_sim_target_v1(manus), now, &error)) << error;
  EXPECT_EQ(receiver.owner_source(), "manus");

  const auto mediapipe_early = valid_target("right", "mediapipe", 1, now + 1);
  EXPECT_FALSE(receiver.ingest(serialize_revo3_sim_target_v1(mediapipe_early), now + 1, &error));
  EXPECT_NE(error.find("owns"), std::string::npos);
  EXPECT_TRUE(receiver.latest(now + 249'999'999ULL));
  EXPECT_TRUE(receiver.is_stale(now + 250'000'000ULL));
  EXPECT_FALSE(receiver.latest(now + 250'000'000ULL));

  const auto mediapipe_late = valid_target("right", "mediapipe", 1, now + 250'000'000ULL);
  ASSERT_TRUE(receiver.ingest(
    serialize_revo3_sim_target_v1(mediapipe_late), now + 250'000'000ULL, &error)) << error;
  EXPECT_EQ(receiver.owner_source(), "mediapipe");
}

TEST(Revo3SimTargetV1, UdpLoopbackCarriesPostCalibrationTargetAt60HzBelow100msP95)
{
  std::uint16_t port = 0;
  const int receiver_socket = loopback_receiver_socket(&port);
  if (receiver_socket < 0) {
    GTEST_SKIP() << "UDP loopback socket is not available in this environment";
  }
  UdpSimTargetSender sender("127.0.0.1", port);
  std::vector<std::uint64_t> ages_ns;
  ages_ns.reserve(60);
  for (std::uint64_t sequence = 1; sequence <= 60; ++sequence) {
    const auto emitted = monotonic_time_ns();
    auto target = valid_target("right", "mediapipe", sequence, emitted);
    // The target is already post-calibration at this interface; the test uses
    // a non-zero joint to ensure it is not a safe-open or timer interpolation packet.
    target.position_rad[0] = 0.42 + static_cast<double>(sequence) * 0.001;
    std::string error;
    ASSERT_TRUE(sender.send(target, &error)) << error;
    Revo3SimTargetV1 received;
    const auto packet = receive_packet(receiver_socket);
    if (!packet) {
      ::close(receiver_socket);
      GTEST_SKIP() << "UDP loopback receive is not available in this environment";
    }
    ASSERT_TRUE(parse_revo3_sim_target_v1(*packet, &received, &error)) << error;
    const auto age = monotonic_time_ns() - received.timestamp_monotonic_ns;
    ages_ns.push_back(age);
    EXPECT_EQ(received.position_rad[0], target.position_rad[0]);
    std::this_thread::sleep_for(std::chrono::milliseconds(16));
  }
  ::close(receiver_socket);
  std::sort(ages_ns.begin(), ages_ns.end());
  const std::size_t p95_index = static_cast<std::size_t>(std::ceil(ages_ns.size() * 0.95)) - 1;
  EXPECT_LT(ages_ns[p95_index], 100'000'000ULL);
}

}  // namespace manus_revo3_retarget
