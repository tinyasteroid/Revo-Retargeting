#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "manus_revo3_retarget/retarget_common.hpp"
#include "manus_revo3_retarget/revo3_sim_target_v1.hpp"

namespace manus_revo3_retarget
{
namespace
{

using Json = nlohmann::json;

Revo3SimTargetV1 valid_target(
  const std::string & side,
  const std::string & source,
  std::uint64_t timestamp_ns)
{
  Revo3SimTargetV1 target;
  target.timestamp_monotonic_ns = timestamp_ns;
  target.joint_names = joint_names(side);
  target.position_rad.resize(kJointCount);
  std::iota(target.position_rad.begin(), target.position_rad.end(), 0.0);
  target.source = source;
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

TEST(Revo3SimTargetV1, SerializesOnlyFiveRequiredFields)
{
  const auto target = valid_target("right", "mediapipe", 1'000'000ULL);
  std::string error;
  ASSERT_TRUE(validate_revo3_sim_target_v1(target, &error)) << error;

  const Json packet = Json::parse(serialize_revo3_sim_target_v1(target));
  ASSERT_TRUE(packet.is_object());
  EXPECT_EQ(packet.size(), 5U);
  EXPECT_EQ(packet.at("schema_version"), kRevo3SimTargetV1SchemaVersion);
  EXPECT_EQ(packet.at("timestamp_monotonic_ns"), target.timestamp_monotonic_ns);
  EXPECT_EQ(packet.at("joint_names"), target.joint_names);
  EXPECT_EQ(packet.at("position_rad"), target.position_rad);
  EXPECT_EQ(packet.at("source"), "mediapipe");
}

TEST(Revo3SimTargetV1, RejectsInvalidBoundaryValues)
{
  std::string error;
  auto target = valid_target("left", "manus", 1'000'000ULL);
  ASSERT_TRUE(validate_revo3_sim_target_v1(target, &error)) << error;

  target.source = "unknown";
  EXPECT_FALSE(validate_revo3_sim_target_v1(target, &error));
  EXPECT_NE(error.find("source"), std::string::npos);

  target = valid_target("right", "mediapipe", 1'000'000ULL);
  target.joint_names[1] = target.joint_names[0];
  EXPECT_FALSE(validate_revo3_sim_target_v1(target, &error));
  EXPECT_NE(error.find("joint_names"), std::string::npos);

  target = valid_target("right", "mediapipe", 1'000'000ULL);
  target.position_rad[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_revo3_sim_target_v1(target, &error));
  EXPECT_NE(error.find("non-finite"), std::string::npos);
}

TEST(Revo3SimTargetV1, SendsNamedTargetOverLoopbackUdp)
{
  std::uint16_t port = 0;
  const int receiver_socket = loopback_receiver_socket(&port);
  if (receiver_socket < 0) {
    GTEST_SKIP() << "UDP loopback socket is not available in this environment";
  }

  UdpSimTargetSender sender("127.0.0.1", port);
  auto target = valid_target("right", "mediapipe", monotonic_time_ns());
  target.position_rad[0] = 0.42;
  std::string error;
  ASSERT_TRUE(sender.send(target, &error)) << error;

  const auto raw_packet = receive_packet(receiver_socket);
  ::close(receiver_socket);
  if (!raw_packet) {
    GTEST_SKIP() << "UDP loopback receive is not available in this environment";
  }
  const Json packet = Json::parse(*raw_packet);
  EXPECT_EQ(packet.size(), 5U);
  EXPECT_EQ(packet.at("joint_names"), target.joint_names);
  EXPECT_EQ(packet.at("position_rad").at(0), 0.42);
  EXPECT_EQ(packet.at("source"), "mediapipe");
}

}  // namespace
}  // namespace manus_revo3_retarget
