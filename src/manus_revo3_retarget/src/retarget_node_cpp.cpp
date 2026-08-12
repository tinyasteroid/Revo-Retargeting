#include <array>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "ament_index_cpp/get_package_prefix.hpp"
#include "manus_revo3_retarget/canonical_hand_adapter.hpp"
#include "manus_revo3_retarget/canonical_watchdog.hpp"
#include "manus_revo3_retarget/revo3_sim_target_v1.hpp"
#include "manus_ros2_msgs/msg/manus_glove.hpp"
#include "rclcpp/rclcpp.hpp"
#include "revo3_retarget_msgs/msg/canonical_hand_state.hpp"
#include "revo3_mit_controller_msgs/msg/revo3_mit_command.hpp"

#include <dlfcn.h>

#include "manus_revo3_retarget/four_finger_retarget.hpp"
#include "manus_revo3_retarget/spread_retarget.hpp"
#include "manus_revo3_retarget/thumb_retarget.hpp"

namespace manus_revo3_retarget
{

using ManusGlove = manus_ros2_msgs::msg::ManusGlove;
using CanonicalHandState = revo3_retarget_msgs::msg::CanonicalHandState;
using Revo3MITCommand = revo3_mit_controller_msgs::msg::Revo3MITCommand;

std::string normalized_hand_side(std::string side)
{
  for (auto & ch : side) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  if (side == "l") {
    return "left";
  }
  if (side == "r") {
    return "right";
  }
  return side;
}

class ThumbPlugin
{
public:
  explicit ThumbPlugin(const std::string & library_path)
  {
    library_ = dlopen(library_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (library_ == nullptr) {
      throw std::runtime_error("dlopen failed for " + library_path + ": " + dlerror_string());
    }
    create_ = load_symbol<CreateFn>("manus_revo3_thumb_create");
    destroy_ = load_symbol<DestroyFn>("manus_revo3_thumb_destroy");
    initialize_ = load_symbol<InitializeFn>("manus_revo3_thumb_initialize");
    set_config_ = load_symbol<SetConfigFn>("manus_revo3_thumb_set_config");
    apply_ = load_symbol<ApplyFn>("manus_revo3_thumb_apply");
    last_iteration_count_ = load_symbol<LastIterationCountFn>("manus_revo3_thumb_last_iteration_count");
    handle_ = create_();
    if (handle_ == nullptr) {
      throw std::runtime_error("thumb plugin create returned null");
    }
  }

  ~ThumbPlugin()
  {
    if (handle_ != nullptr && destroy_ != nullptr) {
      destroy_(handle_);
    }
    if (library_ != nullptr) {
      dlclose(library_);
    }
  }

  ThumbPlugin(const ThumbPlugin &) = delete;
  ThumbPlugin & operator=(const ThumbPlugin &) = delete;

  bool initialize(const std::string & model_base, const std::string & side, std::string * error)
  {
    return initialize_(handle_, model_base.c_str(), side.c_str(), error);
  }

  void set_config(const ThumbConfig & config)
  {
    set_config_(handle_, &config);
  }

  void apply(const Ergonomics & ergonomics, const ManusKeypoints & keypoints, JointArray & q)
  {
    apply_(handle_, &ergonomics, &keypoints, &q);
  }

  int last_iteration_count() const
  {
    return last_iteration_count_(handle_);
  }

private:
  using CreateFn = void * (*)();
  using DestroyFn = void (*)(void *);
  using InitializeFn = bool (*)(void *, const char *, const char *, std::string *);
  using SetConfigFn = void (*)(void *, const ThumbConfig *);
  using ApplyFn = void (*)(void *, const Ergonomics *, const ManusKeypoints *, JointArray *);
  using LastIterationCountFn = int (*)(void *);

  static std::string dlerror_string()
  {
    const char * error = dlerror();
    return error != nullptr ? std::string(error) : std::string("unknown dlopen/dlsym error");
  }

  template<typename T>
  T load_symbol(const char * name)
  {
    dlerror();
    void * symbol = dlsym(library_, name);
    const char * error = dlerror();
    if (error != nullptr || symbol == nullptr) {
      throw std::runtime_error(std::string("dlsym failed for ") + name + ": " + dlerror_string());
    }
    return reinterpret_cast<T>(symbol);
  }

  void * library_{nullptr};
  void * handle_{nullptr};
  CreateFn create_{nullptr};
  DestroyFn destroy_{nullptr};
  InitializeFn initialize_{nullptr};
  SetConfigFn set_config_{nullptr};
  ApplyFn apply_{nullptr};
  LastIterationCountFn last_iteration_count_{nullptr};
};

struct SideState
{
  std::string side;
  std::vector<std::string> names;
  rclcpp::Publisher<Revo3MITCommand>::SharedPtr command_pub;
  rclcpp::Publisher<Revo3MITCommand>::SharedPtr target_pub;
  std::unique_ptr<UdpSimTargetSender> sim_target_sender;
  std::mutex mutex;
  std::optional<Revo3MITCommand> latest_target;
  std::uint64_t sim_target_sequence{0};
  std::string latest_source;
  std::vector<double> start_position;
  std::vector<double> target_position;
  std::vector<double> target_velocity;
  rclcpp::Time start_time;
  rclcpp::Time end_time;
  rclcpp::Time last_target_time;
  bool has_segment{false};
  bool has_last_target{false};
  bool safe_open_active{false};
  CanonicalWatchdog canonical_watchdog;
  FourFingerRetarget four_finger;
  SpreadRetarget spread;
  std::unique_ptr<ThumbPlugin> thumb;
};

class RetargetNodeCpp : public rclcpp::Node
{
public:
  explicit RetargetNodeCpp(const rclcpp::NodeOptions & options)
  : Node("manus_revo3_retarget", options)
  {
    hand_mode_ = string_param("hand_mode", "both");
    use_revo3_namespace_ = bool_param("use_revo3_namespace", true);
    command_topic_suffix_ = string_param("command_topic_suffix", "joint_forward_mit_controller/commands");
    target_topic_suffix_ = string_param("retarget_target_topic_suffix", "joint_forward_mit_controller/retarget_targets");
    input_mode_ = normalized_hand_side(string_param("input_mode", "manus"));
    canonical_input_topic_ = string_param("canonical_input_topic", "/revo3_retarget/canonical_hand_state");
    canonical_source_ = string_param("canonical_source", "mediapipe");
    mit_command_publish_hz_ = double_param("mit_command_publish_hz", 200.0);
    mit_velocity_feedforward_enabled_ = bool_param("mit_velocity_feedforward_enabled", true);
    mit_default_kp_ = double_param("mit_default_kp", 0.4);
    mit_default_kd_ = double_param("mit_default_kd", 0.05);
    canonical_stale_safe_open_enabled_ = bool_param("canonical_stale_safe_open_enabled", true);
    canonical_stale_safe_open_duration_s_ = double_param("canonical_stale_safe_open_duration_s", 1.0);
    canonical_watchdog_timeout_s_ = double_param("canonical_watchdog_timeout_s", 0.25);
    sim_target_udp_enabled_ = bool_param("sim_target_udp_enabled", true);
    sim_target_udp_host_ = string_param("sim_target_udp_host", "127.0.0.1");
    sim_target_udp_port_ = int_param("sim_target_udp_port", 19021);
    sim_target_config_hash_override_ = string_param("sim_target_config_hash", "");

    if (hand_mode_ != "left" && hand_mode_ != "right" && hand_mode_ != "both") {
      throw std::runtime_error("hand_mode must be left, right, or both");
    }
    if (input_mode_ != "manus" && input_mode_ != "canonical") {
      throw std::runtime_error("input_mode must be manus or canonical");
    }
    if (sim_target_udp_enabled_ &&
      (sim_target_udp_host_ != "127.0.0.1" || sim_target_udp_port_ <= 0 ||
      sim_target_udp_port_ > 65535))
    {
      throw std::runtime_error(
              "sim_target UDP sidecar is restricted to 127.0.0.1 with a port in [1, 65535]");
    }
    if (!sim_target_config_hash_override_.empty()) {
      const std::string supplied_hash = sim_target_config_hash_override_;
      const bool is_sha256 = supplied_hash.size() == 71 && supplied_hash.rfind("sha256:", 0) == 0 &&
        std::all_of(supplied_hash.begin() + 7, supplied_hash.end(), [](unsigned char ch) {
          return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f');
        });
      if (!is_sha256) {
        throw std::runtime_error("sim_target_config_hash must be sha256: followed by 64 lower-case hex characters");
      }
    }

    if (hand_mode_ == "left" || hand_mode_ == "both") {
      left_ = create_side("left");
    }
    if (hand_mode_ == "right" || hand_mode_ == "both") {
      right_ = create_side("right");
    }

    sub_0_ = create_subscription<ManusGlove>(
      "/manus_glove_0", 10, [this](ManusGlove::SharedPtr msg) { on_glove(*msg); });
    sub_1_ = create_subscription<ManusGlove>(
      "/manus_glove_1", 10, [this](ManusGlove::SharedPtr msg) { on_glove(*msg); });
    canonical_sub_ = create_subscription<CanonicalHandState>(
      canonical_input_topic_, 10, [this](CanonicalHandState::SharedPtr msg) { on_canonical(*msg); });

    const double period_s = 1.0 / std::max(1.0, mit_command_publish_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period_s)),
      [this]() { publish_latest(); });

    RCLCPP_INFO(get_logger(), "C++ retarget node ready hand_mode=%s input_mode=%s command_hz=%.1f",
      hand_mode_.c_str(), input_mode_.c_str(), mit_command_publish_hz_);
  }

private:
  std::shared_ptr<SideState> create_side(const std::string & side)
  {
    auto state = std::make_shared<SideState>();
    state->side = side;
    state->names = joint_names(side);
    state->command_pub = create_publisher<Revo3MITCommand>(command_topic(side), 10);
    state->target_pub = create_publisher<Revo3MITCommand>(target_topic(side), 10);
    if (sim_target_udp_enabled_) {
      state->sim_target_sender = std::make_unique<UdpSimTargetSender>(
        sim_target_udp_host_, static_cast<std::uint16_t>(sim_target_udp_port_));
    }

    state->four_finger.set_config(load_four_finger_config(side));
    state->spread.set_config(load_spread_config(side));
    state->thumb = std::make_unique<ThumbPlugin>(thumb_plugin_path());
    state->thumb->set_config(load_thumb_config(side));
    const std::string model_base = model_base_path();
    RCLCPP_INFO(get_logger(), "C++ %s thumb Pinocchio description base: %s", side.c_str(), model_base.c_str());
    std::string thumb_error;
    if (!state->thumb->initialize(model_base, side, &thumb_error)) {
      throw std::runtime_error("failed to initialize thumb Pinocchio IK for " + side + ": " + thumb_error);
    }
    RCLCPP_INFO(get_logger(), "C++ %s thumb Pinocchio IK initialized", side.c_str());

    RCLCPP_INFO(get_logger(), "C++ %s retarget -> %s", side.c_str(), command_topic(side).c_str());
    return state;
  }

  FourFingerConfig load_four_finger_config(const std::string & side)
  {
    const std::string p = "legacy_" + side + "_physical_";
    FourFingerConfig cfg;
    cfg.index_angle_scale = double_param(p + "index_angle_scale", 1.0);
    cfg.four_finger_mcp_scale = double_param(p + "four_finger_mcp_scale", 1.0);
    cfg.middle_ring_dip_scale = double_param(p + "middle_ring_dip_scale", 1.0);
    cfg.pinky_angle_scale = double_param(p + "pinky_angle_scale", 1.0);
    cfg.pinky_dip_pip_scale = double_param(p + "pinky_dip_pip_scale", 1.0);
    cfg.pinky_mcp_scale = double_param(p + "pinky_mcp_scale", 1.0);
    cfg.all_finger_angle_scale = double_param(p + "all_finger_angle_scale", 1.0);
    return cfg;
  }

  SpreadConfig load_spread_config(const std::string & side)
  {
    const std::string p = "legacy_" + side + "_physical_";
    SpreadConfig cfg;
    cfg.index_offset_deg = double_param(p + "index_spread_offset_deg", 0.0);
    cfg.middle_offset_deg = double_param(p + "middle_spread_offset_deg", 0.0);
    cfg.ring_offset_deg = double_param(p + "ring_spread_offset_deg", 0.0);
    cfg.pinky_offset_deg = double_param(p + "pinky_spread_offset_deg", 0.0);
    cfg.index_scale = double_param(p + "index_spread_scale", 1.0);
    cfg.middle_scale = double_param(p + "middle_spread_scale", 1.0);
    cfg.ring_scale = double_param(p + "ring_spread_scale", 1.0);
    cfg.pinky_scale = double_param(p + "pinky_spread_scale", 1.0);
    cfg.middle_dynamic = bool_param(p + "middle_spread_dynamic", false);
    cfg.ring_forward_scale = double_param(p + "ring_spread_forward_scale", 1.0);
    cfg.ring_backward_scale = double_param(p + "ring_spread_backward_scale", 1.0);
    cfg.finger_spread_sign = -1.0;
    return cfg;
  }

  ThumbConfig load_thumb_config(const std::string & side)
  {
    const std::string p = "legacy_" + side + "_physical_";
    ThumbConfig cfg;
    cfg.joint_offset_deg = double_param(p + "thumb_joint_offset_deg", 0.0);
    cfg.cmp_offset_deg = double_param(side + "_thumb_cmp_offset_deg_physical", 0.0);
    cfg.cmp_scale = double_param(side + "_thumb_cmp_scale_physical", 1.0);
    cfg.cmr_offset_deg = double_param(p + "thumb_cmr_offset_deg", 0.0);
    cfg.mcp_offset_deg = double_param(p + "thumb_mcp_offset_deg", 0.0);
    cfg.mcp_scale = double_param(p + "thumb_mcp_scale", 1.0);
    cfg.pip_scale = double_param(p + "thumb_pip_scale", 1.0);
    cfg.dip_scale = double_param(p + "thumb_dip_scale", 1.0);
    cfg.spread_sign = side == "left" ? 1.0 : -1.0;
    cfg.manus_out_y_sign = -1.0;
    cfg.reach_scale = double_param(p + "thumb_reach_scale", 1.0);
    cfg.ik_position_scale = double_param(p + "thumb_ik_position_scale", 1.0);
    cfg.pip_ik_scale = double_param(p + "thumb_pip_ik_scale", 1.0);
    cfg.dip_ik_scale = double_param(p + "thumb_dip_ik_scale", 1.0);
    cfg.ema_prev = double_param(p + "thumb_ema_prev", side == "left" ? 0.9 : 0.4);
    cfg.ema_cur = double_param(p + "thumb_ema_cur", side == "left" ? 0.1 : 0.6);
    cfg.ik_posture_weight = double_param("thumb_ik_posture_weight", 0.1);
    cfg.ik_smooth_weight = double_param("thumb_ik_smooth_weight", 0.1);
    cfg.ik_max_iterations = int_param("thumb_ik_max_iterations", 15);
    cfg.ik_max_step_rad = deg_to_rad(double_param("thumb_ik_max_step_deg", 3.0));
    cfg.ik_max_frame_delta_rad = deg_to_rad(double_param("thumb_ik_max_frame_delta_deg", 6.0));
    cfg.ik_damping = double_param("thumb_ik_damping", 0.02);
    cfg.ik_step_size = double_param("thumb_ik_step_size", 0.30);
    cfg.ik_tolerance = double_param("thumb_ik_tolerance", 5e-4);
    return cfg;
  }

  void on_glove(const ManusGlove & msg)
  {
    if (input_mode_ != "manus") {
      return;
    }
    const std::string side = normalized_hand_side(msg.side);
    if (side != "left" && side != "right") {
      RCLCPP_WARN(get_logger(), "rejecting MANUS frame with invalid side=%s", msg.side.c_str());
      return;
    }
    CanonicalHandState canonical = manus_to_canonical(msg, load_thumb_config(side));
    canonical.header.stamp = now();
    if (!canonical.valid) {
      RCLCPP_WARN(get_logger(), "rejecting invalid MANUS frame side=%s", msg.side.c_str());
      clear_side_target(side);
      return;
    }
    retarget_from_canonical(canonical);
  }

  void on_canonical(const CanonicalHandState & msg)
  {
    if (input_mode_ != "canonical") {
      return;
    }
    if (!canonical_source_.empty() && msg.source != canonical_source_) {
      RCLCPP_WARN(get_logger(), "rejecting canonical frame from unexpected source=%s", msg.source.c_str());
      return;
    }
    if (msg.stale) {
      const std::string side = normalized_hand_side(msg.side);
      if (side != "left" && side != "right") {
        RCLCPP_WARN(get_logger(), "rejecting stale canonical frame with invalid side=%s", msg.side.c_str());
        return;
      }
      begin_canonical_safe_open(side);
      return;
    }
    retarget_from_canonical(msg);
  }

  void retarget_from_canonical(const CanonicalHandState & msg)
  {
    RetargetInput input;
    std::string input_error;
    if (!canonical_to_retarget_input(msg, &input, &input_error)) {
      RCLCPP_WARN(get_logger(), "rejecting canonical frame source=%s: %s", msg.source.c_str(), input_error.c_str());
      clear_side_target(normalized_hand_side(msg.side));
      return;
    }

    std::shared_ptr<SideState> state;
    if (input.side == "left" && left_) {
      state = left_;
    } else if (input.side == "right" && right_) {
      state = right_;
    } else {
      RCLCPP_WARN(get_logger(), "rejecting canonical frame for disabled side=%s", input.side.c_str());
      return;
    }

    state->four_finger.set_config(load_four_finger_config(state->side));
    state->spread.set_config(load_spread_config(state->side));
    state->thumb->set_config(load_thumb_config(state->side));

    JointArray q{};
    q.fill(0.0);
    state->four_finger.apply(input.ergonomics, q);
    state->spread.apply(input.ergonomics, q);
    state->thumb->set_config(load_thumb_config(state->side));
    state->thumb->apply(input.ergonomics, input.keypoints, q);

    Revo3MITCommand out;
    out.header.stamp = now();
    out.joint_names = state->names;
    out.position.assign(q.begin(), q.end());
    apply_output_calibration(state->side, state->names, out.position);
    out.velocity.assign(state->names.size(), 0.0);
    out.effort.assign(state->names.size(), 0.0);
    mit_velocity_feedforward_enabled_ = bool_param(
      "mit_velocity_feedforward_enabled", mit_velocity_feedforward_enabled_);
    mit_default_kp_ = double_param("mit_default_kp", mit_default_kp_);
    mit_default_kd_ = double_param("mit_default_kd", mit_default_kd_);
    out.kp = mit_gains_for_joints(state->names, "kp", mit_default_kp_);
    out.kd = mit_gains_for_joints(state->names, "kd", mit_default_kd_);

    {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->safe_open_active = false;
      state->latest_source = msg.source;
      if (input_mode_ == "canonical") {
        state->canonical_watchdog.mark_valid(CanonicalWatchdog::Clock::now());
      }
    }
    // Send the calibrated retarget target itself.  The 200 Hz MIT command path
    // below remains independent and may interpolate it later.
    publish_sim_target(state, out, msg.source, false);
    update_interpolation_target(state, out);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->latest_target) {
        out = *state->latest_target;
      }
    }
    state->target_pub->publish(out);
  }

  void clear_side_target(const std::string & side)
  {
    std::shared_ptr<SideState> state;
    if (side == "left") {
      state = left_;
    } else if (side == "right") {
      state = right_;
    }
    if (!state) {
      return;
    }
    std::lock_guard<std::mutex> lock(state->mutex);
    state->latest_target.reset();
    state->start_position.clear();
    state->target_position.clear();
    state->target_velocity.clear();
    state->has_segment = false;
    state->has_last_target = false;
    state->safe_open_active = false;
    state->canonical_watchdog.reset();
  }

  void begin_canonical_safe_open(const std::string & side)
  {
    std::shared_ptr<SideState> state;
    if (side == "left") {
      state = left_;
    } else if (side == "right") {
      state = right_;
    }
    if (!state) {
      return;
    }
    if (!canonical_stale_safe_open_enabled_) {
      clear_side_target(side);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->safe_open_active) {
        return;
      }
      state->safe_open_active = true;
    }

    Revo3MITCommand out;
    out.header.stamp = now();
    out.joint_names = state->names;
    out.position.assign(state->names.size(), 0.0);
    apply_output_calibration(side, state->names, out.position);
    out.velocity.assign(state->names.size(), 0.0);
    out.effort.assign(state->names.size(), 0.0);
    mit_velocity_feedforward_enabled_ = bool_param(
      "mit_velocity_feedforward_enabled", mit_velocity_feedforward_enabled_);
    mit_default_kp_ = double_param("mit_default_kp", mit_default_kp_);
    mit_default_kd_ = double_param("mit_default_kd", mit_default_kd_);
    out.kp = mit_gains_for_joints(state->names, "kp", mit_default_kp_);
    out.kd = mit_gains_for_joints(state->names, "kd", mit_default_kd_);

    std::string stale_source;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      stale_source = state->latest_source;
    }
    if (stale_source.empty()) {
      stale_source = input_mode_ == "canonical" ? canonical_source_ : "manus";
    }
    // This is a calibrated safe-open target, but its stale flag tells the
    // receiver to stop applying dynamic positions immediately.
    publish_sim_target(state, out, stale_source, true);
    const double duration_s = std::max(canonical_stale_safe_open_duration_s_, min_duration_s());
    update_interpolation_target(state, out, duration_s);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->latest_target) {
        out = *state->latest_target;
      }
    }
    state->target_pub->publish(out);
    RCLCPP_WARN(
      get_logger(), "canonical source stale for side=%s; returning to safe-open over %.3fs",
      side.c_str(), duration_s);
  }

  void publish_latest()
  {
    publish_latest(left_);
    publish_latest(right_);
  }

  void publish_latest(const std::shared_ptr<SideState> & state)
  {
    if (!state) {
      return;
    }
    if (canonical_watchdog_expired(state)) {
      begin_canonical_safe_open(state->side);
    }
    std::optional<Revo3MITCommand> msg;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      msg = sample_command_locked(*state, now());
    }
    if (!msg) {
      return;
    }
    state->command_pub->publish(*msg);
  }

  bool canonical_watchdog_expired(const std::shared_ptr<SideState> & state) const
  {
    if (input_mode_ != "canonical" || !canonical_stale_safe_open_enabled_ ||
      canonical_watchdog_timeout_s_ <= 0.0)
    {
      return false;
    }
    std::lock_guard<std::mutex> lock(state->mutex);
    return !state->safe_open_active &&
      state->canonical_watchdog.expired(CanonicalWatchdog::Clock::now(), canonical_watchdog_timeout_s_);
  }

  std::string sim_target_config_hash(const SideState & state)
  {
    if (!sim_target_config_hash_override_.empty()) {
      return sim_target_config_hash_override_;
    }
    std::ostringstream canonical_config;
    canonical_config << std::setprecision(17);
    canonical_config << "schema_version=1\n"
                     << "side=" << state.side << '\n'
                     << "input_mode=" << input_mode_ << '\n'
                     << "canonical_source=" << canonical_source_ << '\n';
    const FourFingerConfig four_finger = load_four_finger_config(state.side);
    canonical_config << "four_finger="
                     << four_finger.index_angle_scale << ','
                     << four_finger.four_finger_mcp_scale << ','
                     << four_finger.middle_ring_dip_scale << ','
                     << four_finger.pinky_angle_scale << ','
                     << four_finger.pinky_dip_pip_scale << ','
                     << four_finger.pinky_mcp_scale << ','
                     << four_finger.all_finger_angle_scale << '\n';
    const SpreadConfig spread = load_spread_config(state.side);
    canonical_config << "spread="
                     << spread.index_offset_deg << ','
                     << spread.middle_offset_deg << ','
                     << spread.ring_offset_deg << ','
                     << spread.pinky_offset_deg << ','
                     << spread.index_scale << ','
                     << spread.middle_scale << ','
                     << spread.ring_scale << ','
                     << spread.pinky_scale << ','
                     << spread.middle_dynamic << ','
                     << spread.ring_forward_scale << ','
                     << spread.ring_backward_scale << ','
                     << spread.finger_spread_sign << '\n';
    const ThumbConfig thumb = load_thumb_config(state.side);
    canonical_config << "thumb="
                     << thumb.joint_offset_deg << ','
                     << thumb.cmp_offset_deg << ','
                     << thumb.cmp_scale << ','
                     << thumb.cmr_offset_deg << ','
                     << thumb.mcp_offset_deg << ','
                     << thumb.mcp_scale << ','
                     << thumb.pip_scale << ','
                     << thumb.dip_scale << ','
                     << thumb.spread_sign << ','
                     << thumb.manus_out_y_sign << ','
                     << thumb.manus_z_rotation_rad << ','
                     << thumb.manus_scale_xz << ','
                     << thumb.reach_scale << ','
                     << thumb.ik_position_scale << ','
                     << thumb.pip_ik_scale << ','
                     << thumb.dip_ik_scale << ','
                     << thumb.ema_prev << ','
                     << thumb.ema_cur << ','
                     << thumb.ik_posture_weight << ','
                     << thumb.ik_smooth_weight << ','
                     << thumb.ik_max_iterations << ','
                     << thumb.ik_max_step_rad << ','
                     << thumb.ik_max_frame_delta_rad << ','
                     << thumb.ik_damping << ','
                     << thumb.ik_step_size << ','
                     << thumb.ik_tolerance << '\n';
    const std::string prefix = state.side + "_";
    for (const auto & name : state.names) {
      std::string suffix = name;
      if (suffix.rfind(prefix, 0) == 0) {
        suffix = suffix.substr(prefix.size());
      }
      canonical_config << "joint=" << name
                       << ",scale=" << double_param("physical_" + state.side + "_" + suffix + "_scale", 1.0)
                       << ",offset_deg=" << double_param(
        "physical_" + state.side + "_" + suffix + "_offset_deg", 0.0) << '\n';
    }
    return sha256_config_hash(canonical_config.str());
  }

  void publish_sim_target(
    const std::shared_ptr<SideState> & state,
    const Revo3MITCommand & target,
    const std::string & source,
    bool stale)
  {
    if (!sim_target_udp_enabled_ || !state || !state->sim_target_sender) {
      return;
    }
    Revo3SimTargetV1 packet;
    packet.timestamp_monotonic_ns = monotonic_time_ns();
    packet.joint_names = target.joint_names;
    packet.position_rad = target.position;
    packet.source = source;
    packet.valid = !stale;
    packet.stale = stale;
    packet.config_hash = sim_target_config_hash(*state);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      packet.sequence = ++state->sim_target_sequence;
    }
    std::string error;
    if (!state->sim_target_sender->send(packet, &error)) {
      RCLCPP_ERROR(
        get_logger(), "Revo3SimTargetV1 sender rejected side=%s source=%s: %s",
        state->side.c_str(), source.c_str(), error.c_str());
    }
  }

  void update_interpolation_target(
    const std::shared_ptr<SideState> & state,
    Revo3MITCommand & target,
    double requested_duration_s = 0.0)
  {
    const rclcpp::Time target_time(target.header.stamp);
    std::lock_guard<std::mutex> lock(state->mutex);

    const std::vector<double> current_position = sample_position_locked(*state, target_time);
    const std::vector<double> previous_target = state->target_position;
    const bool compatible =
      state->has_segment &&
      state->latest_target &&
      state->latest_target->joint_names == target.joint_names &&
      previous_target.size() == target.position.size();

    double duration_s = default_interpolation_duration_s();
    std::vector<double> target_velocity(target.position.size(), 0.0);
    if (std::isfinite(requested_duration_s) && requested_duration_s > min_duration_s()) {
      duration_s = requested_duration_s;
    } else if (state->has_last_target) {
      const double interval_s = (target_time - state->last_target_time).seconds();
      if (std::isfinite(interval_s) && interval_s > min_duration_s()) {
        duration_s = interval_s;
        if (compatible) {
          for (std::size_t i = 0; i < target.position.size(); ++i) {
            target_velocity[i] = (target.position[i] - previous_target[i]) / interval_s;
          }
        }
      }
    }

    state->start_position = compatible ? current_position : target.position;
    state->target_position = target.position;
    state->target_velocity = target_velocity;
    state->start_time = target_time;
    state->end_time = target_time + rclcpp::Duration::from_seconds(std::max(duration_s, min_duration_s()));
    state->last_target_time = target_time;
    state->has_last_target = true;
    state->has_segment = true;

    target.velocity = velocity_feedforward_enabled() ?
      target_velocity : std::vector<double>(target.position.size(), 0.0);
    state->latest_target = target;
  }

  std::optional<Revo3MITCommand> sample_command_locked(SideState & state, const rclcpp::Time & sample_time)
  {
    if (!state.has_segment || !state.latest_target) {
      return std::nullopt;
    }
    Revo3MITCommand out = *state.latest_target;
    out.header.stamp = sample_time;
    out.position = sample_position_locked(state, sample_time);
    out.velocity = sample_velocity_locked(state);
    return out;
  }

  std::vector<double> sample_position_locked(const SideState & state, const rclcpp::Time & sample_time) const
  {
    if (!state.has_segment || state.start_position.size() != state.target_position.size()) {
      return state.target_position;
    }
    const double duration_s = (state.end_time - state.start_time).seconds();
    if (duration_s <= min_duration_s() || sample_time >= state.end_time) {
      return state.target_position;
    }
    const double alpha = std::clamp((sample_time - state.start_time).seconds() / duration_s, 0.0, 1.0);
    std::vector<double> position(state.target_position.size(), 0.0);
    for (std::size_t i = 0; i < position.size(); ++i) {
      position[i] = state.start_position[i] + alpha * (state.target_position[i] - state.start_position[i]);
    }
    return position;
  }

  std::vector<double> sample_velocity_locked(const SideState & state) const
  {
    if (!state.has_segment) {
      return std::vector<double>(state.target_position.size(), 0.0);
    }
    if (!velocity_feedforward_enabled()) {
      return std::vector<double>(state.target_position.size(), 0.0);
    }
    if (state.target_velocity.size() == state.target_position.size()) {
      return state.target_velocity;
    }
    return std::vector<double>(state.target_position.size(), 0.0);
  }

  static double min_duration_s()
  {
    return 1e-6;
  }

  static double default_interpolation_duration_s()
  {
    return 1.0 / 60.0;
  }

  bool velocity_feedforward_enabled() const
  {
    bool enabled = mit_velocity_feedforward_enabled_;
    if (has_parameter("mit_velocity_feedforward_enabled")) {
      get_parameter("mit_velocity_feedforward_enabled", enabled);
    }
    return enabled;
  }

  void apply_output_calibration(
    const std::string & side,
    const std::vector<std::string> & names,
    std::vector<double> & positions)
  {
    const std::string prefix = side + "_";
    for (std::size_t i = 0; i < names.size() && i < positions.size(); ++i) {
      std::string suffix = names[i];
      if (suffix.rfind(prefix, 0) == 0) {
        suffix = suffix.substr(prefix.size());
      }
      const double scale = double_param("physical_" + side + "_" + suffix + "_scale", 1.0);
      const double offset = deg_to_rad(double_param("physical_" + side + "_" + suffix + "_offset_deg", 0.0));
      positions[i] = positions[i] * scale + offset;
    }
  }

  std::vector<double> mit_gains_for_joints(
    const std::vector<std::string> & names,
    const std::string & field,
    double default_value)
  {
    std::vector<double> values;
    values.reserve(names.size());
    for (const auto & name : names) {
      const double value = double_param("mit_" + name + "_" + field, -1.0);
      values.push_back(std::isfinite(value) && value >= 0.0 ? value : default_value);
    }
    return values;
  }

  std::string command_topic(const std::string & side) const
  {
    return topic_for(side, command_topic_suffix_, "joint_forward_mit_controller/commands");
  }

  std::string target_topic(const std::string & side) const
  {
    return topic_for(side, target_topic_suffix_, "joint_forward_mit_controller/retarget_targets");
  }

  std::string topic_for(const std::string & side, std::string suffix, const std::string & fallback) const
  {
    if (suffix.empty()) {
      suffix = fallback;
    }
    while (!suffix.empty() && suffix.front() == '/') {
      suffix.erase(suffix.begin());
    }
    if (use_revo3_namespace_) {
      return "/revo3_" + side + "/" + suffix;
    }
    return "/" + suffix;
  }

  double double_param(const std::string & name, double fallback)
  {
    if (!has_parameter(name)) {
      declare_parameter<double>(name, fallback);
    }
    double value = fallback;
    get_parameter(name, value);
    return finite_or(value, fallback);
  }

  bool bool_param(const std::string & name, bool fallback)
  {
    if (!has_parameter(name)) {
      declare_parameter<bool>(name, fallback);
    }
    bool value = fallback;
    get_parameter(name, value);
    return value;
  }

  int int_param(const std::string & name, int fallback)
  {
    if (!has_parameter(name)) {
      declare_parameter<int>(name, fallback);
    }
    int value = fallback;
    get_parameter(name, value);
    return value;
  }

  std::string string_param(const std::string & name, const std::string & fallback)
  {
    if (!has_parameter(name)) {
      declare_parameter<std::string>(name, fallback);
    }
    std::string value = fallback;
    get_parameter(name, value);
    return value.empty() ? fallback : value;
  }

  std::string model_base_path()
  {
    const char * env_path = std::getenv("REVO3_MODEL_PATH");
    if (env_path != nullptr && std::string(env_path).size() > 0) {
      return std::string(env_path);
    }
    return ament_index_cpp::get_package_share_directory("revo3_description");
  }

  std::string thumb_plugin_path()
  {
    return (std::filesystem::path(ament_index_cpp::get_package_prefix("manus_revo3_retarget")) / "lib" /
      "libmanus_revo3_retarget_thumb_pinocchio.so").string();
  }

  std::string hand_mode_;
  bool use_revo3_namespace_{true};
  std::string command_topic_suffix_;
  std::string target_topic_suffix_;
  std::string input_mode_;
  std::string canonical_input_topic_;
  std::string canonical_source_;
  double mit_command_publish_hz_{200.0};
  bool mit_velocity_feedforward_enabled_{true};
  double mit_default_kp_{0.4};
  double mit_default_kd_{0.05};
  bool canonical_stale_safe_open_enabled_{true};
  double canonical_stale_safe_open_duration_s_{1.0};
  double canonical_watchdog_timeout_s_{0.25};
  bool sim_target_udp_enabled_{true};
  std::string sim_target_udp_host_{"127.0.0.1"};
  int sim_target_udp_port_{19021};
  std::string sim_target_config_hash_override_;
  std::shared_ptr<SideState> left_;
  std::shared_ptr<SideState> right_;
  rclcpp::Subscription<ManusGlove>::SharedPtr sub_0_;
  rclcpp::Subscription<ManusGlove>::SharedPtr sub_1_;
  rclcpp::Subscription<CanonicalHandState>::SharedPtr canonical_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace manus_revo3_retarget

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);
  options.enable_rosout(false);
  options.start_parameter_services(true);
  options.start_parameter_event_publisher(false);
  auto node = std::make_shared<manus_revo3_retarget::RetargetNodeCpp>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
