#pragma once

#include <string>

#include "manus_revo3_retarget/retarget_common.hpp"
#include "manus_revo3_retarget/thumb_retarget.hpp"
#include "manus_ros2_msgs/msg/manus_glove.hpp"
#include "revo3_retarget_msgs/msg/canonical_hand_state.hpp"

namespace manus_revo3_retarget
{

struct RetargetInput
{
  std::string side;
  Ergonomics ergonomics;
  ManusKeypoints keypoints;
};

revo3_retarget_msgs::msg::CanonicalHandState manus_to_canonical(
  const manus_ros2_msgs::msg::ManusGlove & msg,
  const ThumbConfig & thumb_config);

bool canonical_to_retarget_input(
  const revo3_retarget_msgs::msg::CanonicalHandState & msg,
  RetargetInput * output,
  std::string * error);

}  // namespace manus_revo3_retarget
