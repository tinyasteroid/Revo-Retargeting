#include "manus_revo3_retarget/canonical_hand_adapter.hpp"

#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

namespace manus_revo3_retarget
{

namespace
{
constexpr std::array<const char *, 12> kFlexionNames = {
  "IndexMCPStretch", "IndexPIPStretch", "IndexDIPStretch",
  "MiddleMCPStretch", "MiddlePIPStretch", "MiddleDIPStretch",
  "RingMCPStretch", "RingPIPStretch", "RingDIPStretch",
  "PinkyMCPStretch", "PinkyPIPStretch", "PinkyDIPStretch",
};
constexpr std::array<const char *, 4> kSpreadNames = {
  "IndexSpread", "MiddleSpread", "RingSpread", "PinkySpread",
};
constexpr std::array<const char *, 4> kThumbPostureNames = {
  "ThumbMCPSpread", "ThumbMCPStretch", "ThumbPIPStretch", "ThumbDIPStretch",
};
constexpr std::array<int, 4> kFingerTipNodes = {9, 14, 19, 24};
constexpr int kWristNode = 0;
constexpr int kThumbTipNode = 4;
constexpr int kThumbDistalNode = 3;
constexpr int kThumbProximalNode = 2;

std::string normalized_side(std::string value)
{
  for (auto & ch : value) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  if (value == "l") {
    return "left";
  }
  if (value == "r") {
    return "right";
  }
  return value;
}

bool finite_point(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

Eigen::Vector3d to_eigen(const geometry_msgs::msg::Point & point)
{
  return Eigen::Vector3d(point.x, point.y, point.z);
}

geometry_msgs::msg::Point to_point(const Eigen::Vector3d & point)
{
  geometry_msgs::msg::Point out;
  out.x = point.x();
  out.y = point.y();
  out.z = point.z();
  return out;
}

bool palm_from_source(
  const geometry_msgs::msg::Pose & pose,
  Eigen::Quaterniond * rotation,
  Eigen::Vector3d * translation)
{
  const Eigen::Quaterniond quaternion(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  const double norm = quaternion.norm();
  if (!std::isfinite(quaternion.w()) || !std::isfinite(quaternion.x()) ||
    !std::isfinite(quaternion.y()) || !std::isfinite(quaternion.z()) ||
    !std::isfinite(norm) || norm < 1e-9 || !finite_point(pose.position))
  {
    return false;
  }
  *rotation = quaternion.normalized();
  *translation = to_eigen(pose.position);
  return true;
}

Eigen::Vector3d manus_to_thumb_ik(
  const Eigen::Vector3d & source_point,
  const ThumbConfig & config)
{
  const double c = std::cos(config.manus_z_rotation_rad);
  const double s = std::sin(config.manus_z_rotation_rad);
  const double rot_x = c * source_point.x() - s * source_point.y();
  const double rot_y = s * source_point.x() + c * source_point.y();
  return Eigen::Vector3d(
    rot_x * config.manus_scale_xz,
    config.manus_out_y_sign * rot_y * config.manus_scale_xz,
    source_point.z() * config.manus_scale_xz);
}

void set_error(std::string * error, const std::string & value)
{
  if (error != nullptr) {
    *error = value;
  }
}
}  // namespace

revo3_retarget_msgs::msg::CanonicalHandState manus_to_canonical(
  const manus_ros2_msgs::msg::ManusGlove & msg,
  const ThumbConfig & thumb_config)
{
  using CanonicalHandState = revo3_retarget_msgs::msg::CanonicalHandState;
  CanonicalHandState out;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  out.side = normalized_side(msg.side);
  out.source = "manus";
  out.valid = out.side == "left" || out.side == "right";
  out.stale = false;
  out.tracking_confidence = 1.0F;
  out.finger_flexion_deg.fill(nan);
  out.finger_spread_deg.fill(nan);
  out.finger_tip_valid.fill(false);
  out.thumb_ik_finger_tip_valid.fill(false);
  out.thumb_posture_deg.fill(nan);
  out.thumb_posture_valid.fill(false);

  std::unordered_map<std::string, double> ergonomics;
  for (const auto & item : msg.ergonomics) {
    ergonomics[item.type] = static_cast<double>(item.value);
  }
  auto ergonomic = [&](const char * name) {
    const auto found = ergonomics.find(name);
    return found == ergonomics.end() ? nan : found->second;
  };
  for (std::size_t i = 0; i < kFlexionNames.size(); ++i) {
    out.finger_flexion_deg[i] = ergonomic(kFlexionNames[i]);
    out.valid = out.valid && std::isfinite(out.finger_flexion_deg[i]);
  }
  for (std::size_t i = 0; i < kSpreadNames.size(); ++i) {
    out.finger_spread_deg[i] = ergonomic(kSpreadNames[i]);
    out.valid = out.valid && std::isfinite(out.finger_spread_deg[i]);
  }
  for (std::size_t i = 0; i < kThumbPostureNames.size(); ++i) {
    out.thumb_posture_deg[i] = ergonomic(kThumbPostureNames[i]);
    out.thumb_posture_valid[i] = std::isfinite(out.thumb_posture_deg[i]);
  }

  std::unordered_map<int, geometry_msgs::msg::Pose> nodes;
  for (const auto & node : msg.raw_nodes) {
    nodes[node.node_id] = node.pose;
  }
  const auto wrist = nodes.find(kWristNode);
  Eigen::Quaterniond rotation;
  Eigen::Vector3d translation;
  if (wrist == nodes.end() || !palm_from_source(wrist->second, &rotation, &translation)) {
    out.valid = false;
    return out;
  }
  out.header.frame_id = out.side + "_palm_local_m";
  auto to_palm = [&](int node_id, geometry_msgs::msg::Point * point, bool * valid) {
    const auto found = nodes.find(node_id);
    if (found == nodes.end() || !finite_point(found->second.position)) {
      *valid = false;
      return;
    }
    *point = to_point(rotation.conjugate() * (to_eigen(found->second.position) - translation));
    *valid = finite_point(*point);
  };
  auto to_thumb_ik = [&](int node_id, geometry_msgs::msg::Point * point, bool * valid) {
    const auto found = nodes.find(node_id);
    if (found == nodes.end() || !finite_point(found->second.position)) {
      *valid = false;
      return;
    }
    *point = to_point(manus_to_thumb_ik(to_eigen(found->second.position), thumb_config));
    *valid = finite_point(*point);
  };
  to_palm(kThumbTipNode, &out.thumb_tip, &out.thumb_tip_valid);
  to_palm(kThumbDistalNode, &out.thumb_distal, &out.thumb_distal_valid);
  to_palm(kThumbProximalNode, &out.thumb_proximal, &out.thumb_proximal_valid);
  for (std::size_t i = 0; i < kFingerTipNodes.size(); ++i) {
    to_palm(kFingerTipNodes[i], &out.finger_tips[i], &out.finger_tip_valid[i]);
  }
  to_thumb_ik(kThumbTipNode, &out.thumb_ik_tip, &out.thumb_ik_tip_valid);
  to_thumb_ik(kThumbDistalNode, &out.thumb_ik_distal, &out.thumb_ik_distal_valid);
  to_thumb_ik(kThumbProximalNode, &out.thumb_ik_proximal, &out.thumb_ik_proximal_valid);
  for (std::size_t i = 0; i < kFingerTipNodes.size(); ++i) {
    to_thumb_ik(
      kFingerTipNodes[i], &out.thumb_ik_finger_tips[i], &out.thumb_ik_finger_tip_valid[i]);
  }
  out.valid = out.valid && out.thumb_tip_valid;
  for (const bool valid : out.finger_tip_valid) {
    out.valid = out.valid && valid;
  }
  out.valid = out.valid && out.thumb_ik_tip_valid;
  for (const bool valid : out.thumb_ik_finger_tip_valid) {
    out.valid = out.valid && valid;
  }
  return out;
}

bool canonical_to_retarget_input(
  const revo3_retarget_msgs::msg::CanonicalHandState & msg,
  RetargetInput * output,
  std::string * error)
{
  if (output == nullptr) {
    set_error(error, "output is null");
    return false;
  }
  if (!msg.valid || msg.stale) {
    set_error(error, "canonical frame is invalid or stale");
    return false;
  }
  const std::string side = normalized_side(msg.side);
  if (side != "left" && side != "right") {
    set_error(error, "canonical side must be left or right");
    return false;
  }
  if (msg.source.empty()) {
    set_error(error, "canonical source is empty");
    return false;
  }
  if (!std::isfinite(msg.tracking_confidence) || msg.tracking_confidence < 0.0F ||
    msg.tracking_confidence > 1.0F)
  {
    set_error(error, "tracking confidence must be finite and in [0, 1]");
    return false;
  }
  for (const double value : msg.finger_flexion_deg) {
    if (!std::isfinite(value)) {
      set_error(error, "finger flexion contains a non-finite value");
      return false;
    }
  }
  for (const double value : msg.finger_spread_deg) {
    if (!std::isfinite(value)) {
      set_error(error, "finger spread contains a non-finite value");
      return false;
    }
  }
  if (!msg.thumb_tip_valid || !finite_point(msg.thumb_tip)) {
    set_error(error, "thumb tip is required and must be finite");
    return false;
  }
  if (!msg.thumb_ik_tip_valid || !finite_point(msg.thumb_ik_tip)) {
    set_error(error, "thumb IK tip is required and must be finite");
    return false;
  }
  for (std::size_t i = 0; i < msg.thumb_ik_finger_tips.size(); ++i) {
    if (!msg.thumb_ik_finger_tip_valid[i] || !finite_point(msg.thumb_ik_finger_tips[i])) {
      set_error(error, "all four thumb IK finger tips are required and must be finite");
      return false;
    }
  }
  for (std::size_t i = 0; i < msg.finger_tips.size(); ++i) {
    if (!msg.finger_tip_valid[i] || !finite_point(msg.finger_tips[i])) {
      set_error(error, "all four finger tips are required and must be finite");
      return false;
    }
  }

  RetargetInput input;
  input.side = side;
  input.ergonomics.reserve(kFlexionNames.size() + kSpreadNames.size() + kThumbPostureNames.size());
  for (std::size_t i = 0; i < kFlexionNames.size(); ++i) {
    input.ergonomics[kFlexionNames[i]] = msg.finger_flexion_deg[i];
  }
  for (std::size_t i = 0; i < kSpreadNames.size(); ++i) {
    input.ergonomics[kSpreadNames[i]] = msg.finger_spread_deg[i];
  }
  for (std::size_t i = 0; i < kThumbPostureNames.size(); ++i) {
    if (msg.thumb_posture_valid[i]) {
      if (!std::isfinite(msg.thumb_posture_deg[i])) {
        set_error(error, "enabled thumb posture contains a non-finite value");
        return false;
      }
      input.ergonomics[kThumbPostureNames[i]] = msg.thumb_posture_deg[i];
    }
  }

  input.keypoints[static_cast<std::size_t>(kThumbTipNode)] = to_eigen(msg.thumb_ik_tip);
  if (msg.thumb_ik_distal_valid) {
    if (!finite_point(msg.thumb_ik_distal)) {
      set_error(error, "thumb IK distal is enabled but non-finite");
      return false;
    }
    input.keypoints[static_cast<std::size_t>(kThumbDistalNode)] = to_eigen(msg.thumb_ik_distal);
  }
  if (msg.thumb_ik_proximal_valid) {
    if (!finite_point(msg.thumb_ik_proximal)) {
      set_error(error, "thumb IK proximal is enabled but non-finite");
      return false;
    }
    input.keypoints[static_cast<std::size_t>(kThumbProximalNode)] = to_eigen(msg.thumb_ik_proximal);
  }
  for (std::size_t i = 0; i < kFingerTipNodes.size(); ++i) {
    input.keypoints[static_cast<std::size_t>(kFingerTipNodes[i])] =
      to_eigen(msg.thumb_ik_finger_tips[i]);
  }
  *output = std::move(input);
  return true;
}

}  // namespace manus_revo3_retarget
