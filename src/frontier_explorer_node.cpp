/*
Copyright 2026 Mert Güler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#include "frontier_exploration_ros2/frontier_explorer_node.hpp"
#include "frontier_exploration_ros2/frontier_candidate_export_ros.hpp"

#include <fstream>
#include <cstdio>
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rcutils/logging.h>
#include <rclcpp/duration.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2/exceptions.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <visualization_msgs/msg/marker.hpp>

namespace frontier_exploration_ros2
{

namespace
{
bool has_reason_token(const std::string & reason, const std::string & token)
{
  std::size_t offset = reason.find(token);
  while (offset != std::string::npos) {
    const bool left_boundary = offset == 0U || reason[offset - 1U] == ':' ||
      reason[offset - 1U] == '(' || reason[offset - 1U] == ' ';
    const std::size_t end = offset + token.size();
    const bool right_boundary = end == reason.size() || reason[end] == ':' ||
      reason[end] == ')' || reason[end] == ' ';
    if (left_boundary && right_boundary) {return true;}
    offset = reason.find(token, offset + 1U);
  }
  return false;
}

bool input_refresh_result_reason(const std::string & reason)
{
  return has_reason_token(reason, "INPUT_REFRESH_REQUIRED") ||
    has_reason_token(reason, "INITIAL_CURRENCY_INPUT_REFRESH_REQUIRED") ||
    has_reason_token(reason, "RECOVERABLE_RAW_COST_CHANGE");
}
}  // namespace

namespace
{

#ifndef FRONTIER_EXPLORATION_SOURCE_REVISION
#define FRONTIER_EXPLORATION_SOURCE_REVISION "UNKNOWN"
#endif

constexpr std::size_t kStartupMapRateSampleCount = 3;
constexpr double kStartupMapRateStabilityTolerance = 0.25;

std::string make_candidate_export_session_id()
{
  static std::atomic<std::uint64_t> sequence{0U};
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
  return "frontier-explorer-" + std::to_string(nanoseconds) + "-" +
         std::to_string(++sequence);
}

std::string goal_uuid_string(
  const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr & handle)
{
  if (!handle) {return {};}
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (const auto byte : handle->get_goal_id()) {
    out << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return out.str();
}

std::string json_escape(const std::string & value)
{
  std::string escaped;
  escaped.reserve(value.size());
  for (const char character : value) {
    if (character == '\\' || character == '"') {escaped.push_back('\\');}
    escaped.push_back(character);
  }
  return escaped;
}

bool persist_endgame_map(const std::string & destination, const nav_msgs::msg::OccupancyGrid & msg)
{
    std::ofstream out(destination + ".tmp");
    out << std::setprecision(12) << "{\"frame_id\":\"" << json_escape(msg.header.frame_id)
      << "\",\"stamp_ns\":" << rclcpp::Time(msg.header.stamp).nanoseconds()
      << ",\"width\":" << msg.info.width << ",\"height\":" << msg.info.height
      << ",\"resolution\":" << msg.info.resolution
      << ",\"origin_x\":" << msg.info.origin.position.x
      << ",\"origin_y\":" << msg.info.origin.position.y
      << ",\"origin_qx\":" << msg.info.origin.orientation.x
      << ",\"origin_qy\":" << msg.info.origin.orientation.y
      << ",\"origin_qz\":" << msg.info.origin.orientation.z
      << ",\"origin_qw\":" << msg.info.origin.orientation.w << ",\"data\":[";
    for (size_t i=0; i<msg.data.size(); ++i) {if(i) {out << ',';} out << int(msg.data[i]);}
    out << "]}\n"; out.close();
    return bool(out) && std::rename((destination + ".tmp").c_str(), destination.c_str()) == 0;
}

bool valid_goal_uuid(const std::string & value)
{
  if (value.size() != 32U) {
    return false;
  }
  return std::all_of(value.begin(), value.end(), [](unsigned char c) {
      return std::isxdigit(c) != 0;
    });
}

// Adapts Nav2 goal handle API to the core's transport-agnostic interface.
class NavigateGoalHandleAdapter : public GoalHandleInterface
{
public:
  using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
  using CancelRequester = std::function<void(
    const std::shared_ptr<NavigateGoalHandle> &,
    std::function<void(bool accepted, const std::string & error_message)>)>;

  NavigateGoalHandleAdapter(
    std::shared_ptr<NavigateGoalHandle> handle,
    CancelRequester cancel_requester)
  : handle_(std::move(handle)), cancel_requester_(std::move(cancel_requester))
  {
  }

  void cancel_goal_async(
    std::function<void(bool accepted, const std::string & error_message)> callback) override
  {
    cancel_requester_(handle_, std::move(callback));
  }

private:
  std::shared_ptr<NavigateGoalHandle> handle_;
  CancelRequester cancel_requester_;
};

}  // namespace

FrontierExplorerNode::FrontierExplorerNode(const rclcpp::NodeOptions & options)
: Node("frontier_explorer", options)
{
  // Declare full user-facing integration surface (topics, behavior, QoS, integration hooks).
  // Topic/action defaults are namespace-aware (no leading slash) for multi-robot composability.
  this->declare_parameter<std::string>("map_topic", "map");
  this->declare_parameter<std::string>("costmap_topic", "global_costmap/costmap");
  this->declare_parameter<std::string>("local_costmap_topic", "local_costmap/costmap");
  this->declare_parameter<std::string>("navigate_to_pose_action_name", "navigate_to_pose");
  this->declare_parameter<std::string>("global_frame", "map");
  this->declare_parameter<std::string>("robot_base_frame", "base_footprint");
  this->declare_parameter<std::string>("frontier_marker_topic", "explore/frontiers");
  this->declare_parameter<std::string>("selected_frontier_topic", "explore/selected_frontier");
  this->declare_parameter<std::string>("optimized_map_topic", "explore/optimized_map");
  this->declare_parameter<std::string>("map_qos_durability", "transient_local");
  this->declare_parameter<std::string>("map_qos_reliability", "reliable");
  this->declare_parameter<int>("map_qos_depth", 1);
  this->declare_parameter<bool>("map_qos_autodetect_on_startup", false);
  this->declare_parameter<double>("map_qos_autodetect_timeout_s", 2.0);
  this->declare_parameter<std::string>("costmap_qos_reliability", "reliable");
  this->declare_parameter<int>("costmap_qos_depth", 10);
  this->declare_parameter<std::string>("local_costmap_qos_reliability", "inherit");
  this->declare_parameter<int>("local_costmap_qos_depth", -1);
  this->declare_parameter<double>("frontier_marker_scale", 0.15);
  this->declare_parameter<bool>("autostart", true);
  this->declare_parameter<bool>("control_service_enabled", true);
  this->declare_parameter<bool>("frontier_map_optimization_enabled", true);
  this->declare_parameter<double>("sigma_s", 2.0);
  this->declare_parameter<double>("sigma_r", 30.0);
  this->declare_parameter<int>("dilation_kernel_radius_cells", 1);
  this->declare_parameter<double>("sensor_effective_range_m", 1.5);
  this->declare_parameter<double>("weight_distance_wd", 1.0);
  this->declare_parameter<double>("weight_gain_ws", 1.0);
  this->declare_parameter<double>("max_linear_speed_vmax", 0.5);
  this->declare_parameter<double>("max_angular_speed_wmax", 1.0);
  // Solver selection stays MRTSP-specific, while the bounded-DP limits are named
  // by algorithm so the same controls can describe other DP-based route policies.
  this->declare_parameter<std::string>("mrtsp_solver", "dp");
  this->declare_parameter<int>("dp_solver_candidate_limit", 15);
  this->declare_parameter<int>("dp_planning_horizon", 10);
  this->declare_parameter<int>("occ_threshold", 50);
  this->declare_parameter<int>("min_frontier_size_cells", 5);
  this->declare_parameter<double>("frontier_candidate_min_goal_distance_m", 0.0);
  this->declare_parameter<double>("frontier_selection_min_distance", 0.5);
  this->declare_parameter<bool>("escape_enabled", false);
  this->declare_parameter<double>("frontier_visit_tolerance", 0.30);
  this->declare_parameter<bool>("goal_preemption_enabled", false);
  this->declare_parameter<bool>("goal_skip_on_blocked_goal", false);
  this->declare_parameter<double>("goal_preemption_min_interval_s", 2.0);
  this->declare_parameter<double>("goal_preemption_lidar_range_m", 12.0);
  this->declare_parameter<double>("goal_preemption_lidar_fov_deg", 360.0);
  this->declare_parameter<double>("goal_preemption_lidar_ray_step_deg", 1.0);
  this->declare_parameter<double>("goal_preemption_complete_if_within_m", 0.0);
  this->declare_parameter<double>("goal_preemption_lidar_min_reveal_length_m", 0.5);
  this->declare_parameter<double>("goal_preemption_lidar_yaw_offset_deg", 0.0);
  this->declare_parameter<bool>("post_goal_settle_enabled", true);
  this->declare_parameter<double>("post_goal_min_settle", 0.80);
  this->declare_parameter<double>("map_processing_rate_hz", 1.0);
  this->declare_parameter<bool>("return_to_start_on_complete", true);
  this->declare_parameter<std::string>("all_frontiers_suppressed_behavior", "stay");
  this->declare_parameter<bool>("frontier_suppression_enabled", false);
  this->declare_parameter<int>("frontier_suppression_attempt_threshold", 3);
  this->declare_parameter<double>("frontier_suppression_base_size_m", 1.0);
  this->declare_parameter<double>("frontier_suppression_expansion_size_m", 0.5);
  this->declare_parameter<double>("frontier_suppression_timeout_s", 90.0);
  this->declare_parameter<double>("frontier_suppression_no_progress_timeout_s", 20.0);
  this->declare_parameter<double>("frontier_suppression_progress_epsilon_m", 0.05);
  this->declare_parameter<double>("frontier_suppression_startup_grace_period_s", 15.0);
  this->declare_parameter<int>("frontier_suppression_max_attempt_records", 256);
  this->declare_parameter<int>("frontier_suppression_max_regions", 64);
  this->declare_parameter<bool>("completion_event_enabled", false);
  this->declare_parameter<std::string>("completion_event_topic", "exploration_complete");
  this->declare_parameter<bool>("episode_boundary_observation_enabled", false);
  this->declare_parameter<std::string>("episode_boundary_episode_id", "");
  this->declare_parameter<std::string>("episode_boundary_event_topic", "/explore/episode_boundary_event");
  this->declare_parameter<bool>("tag_ch2_candidate_export_enabled", false);
  this->declare_parameter<std::string>("tag_ch2_decision_mode", "original_mrtsp");
  this->declare_parameter<std::string>("tag_ch2_selection_strategy", "FULL_PLANCOST_DA_DIRECTION_V1");
  this->declare_parameter<std::string>("ours_endgame_policy_mode", "off");
  this->declare_parameter<std::string>("ours_endgame_evidence_directory", "");
  this->declare_parameter<int>("ours_endgame_max_candidates", 2);
  this->declare_parameter<double>("ours_endgame_max_reveal_m", 0.5);
  this->declare_parameter<double>("ours_endgame_min_distance_m", 8.0);
  this->declare_parameter<double>("ours_endgame_min_distance_gain_ratio", 16.0);
  this->declare_parameter<double>("ours_endgame_progress_window_s", 30.0);
  this->declare_parameter<double>("ours_endgame_min_motion_m", 5.0);
  this->declare_parameter<double>("ours_endgame_max_new_known_m2", 0.25);
  this->declare_parameter<double>("ours_endgame_max_unknown_m2", 2.0);
  this->declare_parameter<int>("ours_endgame_max_flood_cells", 20000);
  this->declare_parameter<double>("ours_endgame_max_map_gap_s", 5.0);
  this->declare_parameter<int>("ours_endgame_min_progress_samples", 10);
  this->declare_parameter<bool>("tag_ch2_baseline_fallback_enabled", false);
  this->declare_parameter<int>("tag_ch2_input_refresh_max_consecutive_failures", 6);
  this->declare_parameter<double>("tag_ch2_input_refresh_max_wall_time_s", 8.0);
  this->declare_parameter<bool>("tag_ch2_legacy_decision_path_enabled", false);
  this->declare_parameter<std::string>(
    "tag_ch2_candidate_export_topic", "explore/tag_ch2/frontier_batch");
  this->declare_parameter<int>("tag_ch2_candidate_export_qos_depth", 10);
  this->declare_parameter<int>("tag_ch2_max_decision_requests", 15);
  this->declare_parameter<int>("tag_ch2_max_navigate_submissions", 10);

  // Read navigation/exploration behavior parameters first; QoS parsing is handled separately.
  params_.map_topic = this->get_parameter("map_topic").as_string();
  params_.costmap_topic = this->get_parameter("costmap_topic").as_string();
  params_.local_costmap_topic = this->get_parameter("local_costmap_topic").as_string();
  params_.navigate_to_pose_action_name = this->get_parameter("navigate_to_pose_action_name").as_string();
  params_.global_frame = this->get_parameter("global_frame").as_string();
  params_.robot_base_frame = this->get_parameter("robot_base_frame").as_string();
  params_.frontier_marker_topic = this->get_parameter("frontier_marker_topic").as_string();
  params_.selected_frontier_topic = this->get_parameter("selected_frontier_topic").as_string();
  params_.optimized_map_topic = this->get_parameter("optimized_map_topic").as_string();
  params_.frontier_marker_scale = this->get_parameter("frontier_marker_scale").as_double();
  autostart_ = this->get_parameter("autostart").as_bool();
  tag_ch2_max_decision_requests_ = static_cast<std::size_t>(std::max<std::int64_t>(0, this->get_parameter("tag_ch2_max_decision_requests").as_int()));
  tag_ch2_max_navigate_submissions_ = static_cast<std::size_t>(std::max<std::int64_t>(0, this->get_parameter("tag_ch2_max_navigate_submissions").as_int()));
  control_service_enabled_ = this->get_parameter("control_service_enabled").as_bool();
  if (!autostart_ && !control_service_enabled_) {
    control_service_enabled_ = true;
    RCLCPP_WARN(
      this->get_logger(),
      "control_service_enabled=false is ignored when autostart=false; control service remains enabled");
  }
  params_.frontier_map_optimization_enabled = this->get_parameter(
    "frontier_map_optimization_enabled").as_bool();
  params_.sigma_s = this->get_parameter("sigma_s").as_double();
  params_.sigma_r = this->get_parameter("sigma_r").as_double();
  params_.dilation_kernel_radius_cells = this->get_parameter("dilation_kernel_radius_cells").as_int();
  params_.sensor_effective_range_m = this->get_parameter("sensor_effective_range_m").as_double();
  params_.weight_distance_wd = this->get_parameter("weight_distance_wd").as_double();
  params_.weight_gain_ws = this->get_parameter("weight_gain_ws").as_double();
  params_.max_linear_speed_vmax = this->get_parameter("max_linear_speed_vmax").as_double();
  params_.max_angular_speed_wmax = this->get_parameter("max_angular_speed_wmax").as_double();
  params_.mrtsp_solver = this->get_parameter("mrtsp_solver").as_string();
  // ROS parameters are read as signed integers, then converted to positive size_t
  // limits before they enter the solver configuration.
  const auto dp_solver_candidate_limit = this->get_parameter(
    "dp_solver_candidate_limit").as_int();
  params_.dp_solver_candidate_limit = dp_solver_candidate_limit > 0 ?
    static_cast<std::size_t>(dp_solver_candidate_limit) : 1U;
  const auto dp_planning_horizon = this->get_parameter("dp_planning_horizon").as_int();
  params_.dp_planning_horizon = dp_planning_horizon > 0 ?
    static_cast<std::size_t>(dp_planning_horizon) : 1U;
  params_.occ_threshold = this->get_parameter("occ_threshold").as_int();
  params_.min_frontier_size_cells = this->get_parameter("min_frontier_size_cells").as_int();
  params_.frontier_candidate_min_goal_distance_m = this->get_parameter(
    "frontier_candidate_min_goal_distance_m").as_double();
  params_.frontier_selection_min_distance = this->get_parameter(
    "frontier_selection_min_distance").as_double();
  params_.escape_enabled = this->get_parameter("escape_enabled").as_bool();
  params_.frontier_visit_tolerance = this->get_parameter("frontier_visit_tolerance").as_double();
  params_.goal_preemption_enabled = this->get_parameter(
    "goal_preemption_enabled").as_bool();
  params_.goal_skip_on_blocked_goal = this->get_parameter("goal_skip_on_blocked_goal").as_bool();
  params_.goal_preemption_min_interval_s = this->get_parameter("goal_preemption_min_interval_s").as_double();
  params_.goal_preemption_lidar_range_m = this->get_parameter(
    "goal_preemption_lidar_range_m").as_double();
  params_.goal_preemption_lidar_fov_deg = this->get_parameter(
    "goal_preemption_lidar_fov_deg").as_double();
  params_.goal_preemption_lidar_ray_step_deg = this->get_parameter(
    "goal_preemption_lidar_ray_step_deg").as_double();
  params_.goal_preemption_complete_if_within_m = this->get_parameter(
    "goal_preemption_complete_if_within_m").as_double();
  params_.goal_preemption_lidar_min_reveal_length_m = this->get_parameter(
    "goal_preemption_lidar_min_reveal_length_m").as_double();
  params_.goal_preemption_lidar_yaw_offset_deg = this->get_parameter(
    "goal_preemption_lidar_yaw_offset_deg").as_double();
  params_.post_goal_settle_enabled = this->get_parameter("post_goal_settle_enabled").as_bool();
  params_.post_goal_min_settle = this->get_parameter("post_goal_min_settle").as_double();
  params_.map_processing_rate_hz = this->get_parameter("map_processing_rate_hz").as_double();
  params_.return_to_start_on_complete = this->get_parameter("return_to_start_on_complete").as_bool();
  params_.all_frontiers_suppressed_behavior = this->get_parameter(
    "all_frontiers_suppressed_behavior").as_string();
  params_.frontier_suppression_enabled = this->get_parameter("frontier_suppression_enabled").as_bool();
  params_.frontier_suppression_attempt_threshold = this->get_parameter(
    "frontier_suppression_attempt_threshold").as_int();
  params_.frontier_suppression_base_size_m = this->get_parameter(
    "frontier_suppression_base_size_m").as_double();
  params_.frontier_suppression_expansion_size_m = this->get_parameter(
    "frontier_suppression_expansion_size_m").as_double();
  params_.frontier_suppression_timeout_s = this->get_parameter(
    "frontier_suppression_timeout_s").as_double();
  params_.frontier_suppression_no_progress_timeout_s = this->get_parameter(
    "frontier_suppression_no_progress_timeout_s").as_double();
  params_.frontier_suppression_progress_epsilon_m = this->get_parameter(
    "frontier_suppression_progress_epsilon_m").as_double();
  params_.frontier_suppression_startup_grace_period_s = this->get_parameter(
    "frontier_suppression_startup_grace_period_s").as_double();
  params_.frontier_suppression_max_attempt_records = this->get_parameter(
    "frontier_suppression_max_attempt_records").as_int();
  params_.frontier_suppression_max_regions = this->get_parameter(
    "frontier_suppression_max_regions").as_int();
  candidate_export_enabled_ = this->get_parameter(
    "tag_ch2_candidate_export_enabled").as_bool();
  candidate_export_topic_ = this->get_parameter(
    "tag_ch2_candidate_export_topic").as_string();
  const auto candidate_export_depth = this->get_parameter(
    "tag_ch2_candidate_export_qos_depth").as_int();
  candidate_export_qos_depth_ = candidate_export_depth > 0 ?
    static_cast<std::size_t>(candidate_export_depth) : 1U;
  if (candidate_export_enabled_ && candidate_export_topic_.empty()) {
    throw std::invalid_argument(
            "tag_ch2_candidate_export_topic must not be empty when export is enabled");
  }
  params_.tag_ch2_candidate_export_enabled = candidate_export_enabled_;
  params_.tag_ch2_decision_mode = this->get_parameter("tag_ch2_decision_mode").as_string();
  params_.tag_ch2_selection_strategy = this->get_parameter("tag_ch2_selection_strategy").as_string();
  params_.ours_endgame_policy_mode = this->get_parameter("ours_endgame_policy_mode").as_string();
  params_.ours_endgame_max_candidates = this->get_parameter("ours_endgame_max_candidates").as_int();
  params_.ours_endgame_max_reveal_m = this->get_parameter("ours_endgame_max_reveal_m").as_double();
  params_.ours_endgame_min_distance_m = this->get_parameter("ours_endgame_min_distance_m").as_double();
  params_.ours_endgame_min_distance_gain_ratio = this->get_parameter("ours_endgame_min_distance_gain_ratio").as_double();
  params_.ours_endgame_progress_window_s = this->get_parameter("ours_endgame_progress_window_s").as_double();
  params_.ours_endgame_min_motion_m = this->get_parameter("ours_endgame_min_motion_m").as_double();
  params_.ours_endgame_max_new_known_m2 = this->get_parameter("ours_endgame_max_new_known_m2").as_double();
  params_.ours_endgame_max_unknown_m2 = this->get_parameter("ours_endgame_max_unknown_m2").as_double();
  params_.ours_endgame_max_flood_cells = this->get_parameter("ours_endgame_max_flood_cells").as_int();
  params_.ours_endgame_max_map_gap_s = this->get_parameter("ours_endgame_max_map_gap_s").as_double();
  params_.ours_endgame_min_progress_samples = this->get_parameter("ours_endgame_min_progress_samples").as_int();
  tag_ch2_legacy_decision_path_enabled_ =
    this->get_parameter("tag_ch2_legacy_decision_path_enabled").as_bool();
  params_.tag_ch2_baseline_fallback_enabled = this->get_parameter(
    "tag_ch2_baseline_fallback_enabled").as_bool();
  params_.tag_ch2_input_refresh_max_consecutive_failures = static_cast<std::size_t>(std::max<std::int64_t>(
    1, this->get_parameter("tag_ch2_input_refresh_max_consecutive_failures").as_int()));
  params_.tag_ch2_input_refresh_max_wall_time_s = std::max(
    0.001, this->get_parameter("tag_ch2_input_refresh_max_wall_time_s").as_double());
  if (params_.tag_ch2_decision_mode != "original_mrtsp" &&
    params_.tag_ch2_decision_mode != "tag_ch2_refinement") {
    throw std::invalid_argument("tag_ch2_decision_mode must be original_mrtsp or tag_ch2_refinement");
  }
  const bool full_plancost_strategy =
    params_.tag_ch2_selection_strategy.rfind("FULL_PLANCOST_", 0) == 0;
  if (!full_plancost_strategy && params_.tag_ch2_selection_strategy != "original_mrtsp") {
    throw std::invalid_argument(
      "tag_ch2_selection_strategy must be original_mrtsp or FULL_PLANCOST_* ");
  }
  params_.tag_ch2_candidate_export_session_id = candidate_export_enabled_ ?
    make_candidate_export_session_id() : "DISABLED";
  completion_event_config_.enabled = this->get_parameter("completion_event_enabled").as_bool();
  completion_event_config_.topic = this->get_parameter("completion_event_topic").as_string();
  if (completion_event_config_.enabled && completion_event_config_.topic.empty()) {
    throw std::runtime_error(
            "completion_event_topic must be set when completion_event_enabled=true");
  }
  episode_observation_enabled_ = this->get_parameter(
    "episode_boundary_observation_enabled").as_bool();
  episode_observation_id_ = this->get_parameter("episode_boundary_episode_id").as_string();
  if (episode_observation_enabled_ && episode_observation_id_.empty()) {
    throw std::runtime_error(
            "episode_boundary_episode_id must be set when observation is enabled");
  }
  params_.tag_ch2_run_id = episode_observation_id_.empty() ?
    "NOT_AVAILABLE" : episode_observation_id_;
  // At this point, params_ contains only behavior parameters; QoS is parsed separately below.

  try {
    // Parse and validate QoS strings once at startup for explicit, predictable runtime profiles.
    topic_qos_profiles_ = resolve_topic_qos_profiles(
      this->get_parameter("map_qos_durability").as_string(),
      this->get_parameter("map_qos_reliability").as_string(),
      this->get_parameter("map_qos_depth").as_int(),
      this->get_parameter("costmap_qos_reliability").as_string(),
      this->get_parameter("costmap_qos_depth").as_int(),
      this->get_parameter("local_costmap_qos_reliability").as_string(),
      this->get_parameter("local_costmap_qos_depth").as_int());
  } catch (const std::exception & exc) {
    throw std::runtime_error(std::string("Invalid QoS parameter configuration: ") + exc.what());
  }

  map_qos_autodetect_on_startup_ = this->get_parameter("map_qos_autodetect_on_startup").as_bool();
  map_qos_autodetect_timeout_s_ = std::max(
    0.2,
    this->get_parameter("map_qos_autodetect_timeout_s").as_double());
  // Timeout lower bound avoids too-fast timer churn in startup autodetect mode.

  navigate_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(
    this,
    params_.navigate_to_pose_action_name);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (completion_event_config_.enabled) {
    auto completion_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    completion_qos.reliable();
    completion_qos.transient_local();
    completion_event_pub_ = this->create_publisher<std_msgs::msg::Empty>(
      completion_event_config_.topic,
      completion_qos);
  }
  if (episode_observation_enabled_) {
    auto event_qos = rclcpp::QoS(rclcpp::KeepLast(32));
    event_qos.reliable();
    event_qos.transient_local();
    episode_boundary_event_pub_ = this->create_publisher<std_msgs::msg::String>(
      this->get_parameter("episode_boundary_event_topic").as_string(), event_qos);
  }
  frontier_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    params_.frontier_marker_topic,
    10);
  selected_frontier_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    params_.selected_frontier_topic,
    10);
  optimized_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    params_.optimized_map_topic,
    10);
  if (candidate_export_enabled_) {
    auto export_qos = rclcpp::QoS(rclcpp::KeepLast(candidate_export_qos_depth_));
    export_qos.reliable();
    export_qos.durability_volatile();
    candidate_export_pub_ = this->create_publisher<msg::TagCh2FrontierBatch>(
      candidate_export_topic_, export_qos);
  }
  if (params_.tag_ch2_decision_mode == "tag_ch2_refinement") {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)); qos.reliable(); qos.durability_volatile();
    tag_ch2_decision_request_pub_ = this->create_publisher<msg::TagCh2DecisionRequest>(
      "/explore/tag_ch2/decision_request", qos);
    tag_ch2_decision_cancel_pub_ = this->create_publisher<msg::TagCh2DecisionCancel>(
      "/explore/tag_ch2/decision_cancel", qos);
    tag_ch2_decision_result_sub_ = this->create_subscription<msg::TagCh2DecisionResult>(
      "/explore/tag_ch2/decision_result", qos,
      [this](msg::TagCh2DecisionResult::ConstSharedPtr message) {
        receiveTagCh2DecisionResult(message);
      });
  }
  if (control_service_enabled_) {
    auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    state_qos.reliable();
    state_qos.transient_local();
    control_state_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/explore/control_state", state_qos);
    control_service_ = this->create_service<srv::ControlExploration>(
      "control_exploration",
      std::bind(
        &FrontierExplorerNode::handleControlRequest,
        this,
        std::placeholders::_1,
        std::placeholders::_2));
    RCLCPP_INFO(
      this->get_logger(),
      "Control service ready: '%s'",
      control_service_->get_service_name());
    publishControlState("constructor");
  } else {
    RCLCPP_INFO(this->get_logger(), "Control service is disabled by configuration");
  }

  // Core callbacks keep core logic independent from ROS transport and threading details.
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = [this]() {return this->get_clock()->now().nanoseconds();};
  callbacks.steady_now_ns = []() {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    };
  callbacks.get_current_pose = [this]() {return this->getCurrentPose();};
  callbacks.get_current_pose_metadata = [this]() {return last_robot_pose_metadata_;};
  callbacks.wait_for_action_server = [this](double timeout_sec) {
      // Core uses a bounded wait to avoid hard-blocking in dispatch path.
      return navigate_to_pose_client_->wait_for_action_server(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(timeout_sec)));
    };
  callbacks.dispatch_goal_request = [this](const GoalDispatchRequest & request) {
      this->dispatchGoalRequest(request);
    };
  callbacks.publish_frontier_markers = [this](const FrontierSequence & frontiers) {
      this->publishFrontierMarkers(frontiers);
    };
  callbacks.publish_selected_frontier_pose = [this](const geometry_msgs::msg::PoseStamped & pose) {
      this->publishSelectedFrontierPose(pose);
    };
  callbacks.publish_optimized_map = [this](const nav_msgs::msg::OccupancyGrid & map_msg) {
      this->publishOptimizedMap(map_msg);
    };
  callbacks.publish_candidate_batch = [this](
    const FrontierDecisionBatchObservation & observation) {
      this->publishCandidateBatch(observation);
    };
  callbacks.request_tag_ch2_decision = [this](
    std::uint64_t decision_id, const geometry_msgs::msg::Pose & pose,
    const FrontierSequence & sequence) {
      return this->requestTagCh2Decision(decision_id, pose, sequence);
    };
  if (params_.tag_ch2_decision_mode == "tag_ch2_refinement") {
    if (params_.tag_ch2_selection_strategy == "heuristic_dp") {
      params_.tag_ch2_selection_policy = std::make_shared<HeuristicDpPolicy>(
        callbacks.request_tag_ch2_decision);
    } else if (full_plancost_strategy) {
      params_.tag_ch2_selection_policy = std::make_shared<TagCh2SelectionPolicy>(
        callbacks.request_tag_ch2_decision);
    } else {
      params_.tag_ch2_selection_policy = std::make_shared<RiskSensitiveRefinementPolicy>(
        callbacks.request_tag_ch2_decision);
    }
  }
  callbacks.on_ours_satisficing_stop = [this]() {
      this->publishEpisodeBoundaryEvent("OURS_SATISFICING_STOP");
    };
  callbacks.on_endgame_evaluation = [this](const std::string & record) {
      const auto directory = this->get_parameter("ours_endgame_evidence_directory").as_string();
      if (!directory.empty()) {
        if (core_ && core_->map && !persist_endgame_map(directory + "/ours_endgame_map_" +
          std::to_string(core_->map_generation) + ".json", core_->map->map())) {
          RCLCPP_ERROR(this->get_logger(), "ENDGAME_FROZEN_MAP_EVIDENCE_WRITE_FAILED");
        }
        std::ofstream out(directory + "/ours_endgame_evaluations.jsonl", std::ios::app);
        out << record << '\n'; out.flush();
        if (!out) {RCLCPP_ERROR(this->get_logger(), "ENDGAME_EVIDENCE_WRITE_FAILED");}
      }
    };
  callbacks.on_endgame_progress_reset = [this](
    const std::string & record, const nav_msgs::msg::OccupancyGrid & map_msg) {
      const auto directory = this->get_parameter("ours_endgame_evidence_directory").as_string();
      if (directory.empty()) {return;}
      const auto generation = core_ ? core_->map_generation + 1 : 0;
      if (!persist_endgame_map(directory + "/ours_endgame_reset_map_" +
        std::to_string(generation) + ".json", map_msg)) {
        RCLCPP_ERROR(this->get_logger(), "ENDGAME_RESET_MAP_EVIDENCE_WRITE_FAILED");
      }
      std::ofstream out(directory + "/ours_endgame_progress_resets.jsonl", std::ios::app);
      out << record << '\n'; out.flush();
      if (!out) {RCLCPP_ERROR(this->get_logger(), "ENDGAME_RESET_EVIDENCE_WRITE_FAILED");}
    };
  callbacks.on_endgame_progress_observation = [this](const std::string & record) {
      const auto directory = this->get_parameter("ours_endgame_evidence_directory").as_string();
      if (directory.empty()) {return;}
      std::ofstream out(directory + "/ours_endgame_progress_observations.jsonl", std::ios::app);
      out << record << '\n'; out.flush();
      if (!out) {RCLCPP_ERROR(this->get_logger(), "ENDGAME_PROGRESS_EVIDENCE_WRITE_FAILED");}
    };
  callbacks.on_exploration_complete = [this]() {
      if (!episode_frontier_exhausted_published_) {
        if (this->publishEpisodeBoundaryEvent("FRONTIER_EXHAUSTED")) {
          episode_frontier_exhausted_published_ = true;
        }
      }
      this->publishCompletionEvent();
    };
  callbacks.on_return_to_start_succeeded = [this](int dispatch_id) {
    const auto it = navigate_goal_uuid_by_dispatch_.find(dispatch_id);
    if (it == navigate_goal_uuid_by_dispatch_.end() || !valid_goal_uuid(it->second)) {
      RCLCPP_WARN(this->get_logger(),
        "RETURN_UUID_NOT_VERIFIED: no valid accepted return goal UUID for dispatch_id=%d",
        dispatch_id);
      return;
    }
    publishEpisodeBoundaryEvent(
      "RETURN_SUCCEEDED", dispatch_id, it->second,
      action_msgs::msg::GoalStatus::STATUS_SUCCEEDED);
  };
  callbacks.debug_outputs_enabled = [this]() {
      return this->debugOutputsEnabled();
    };
  callbacks.log_debug = [this](const std::string & message) {
      RCLCPP_DEBUG(this->get_logger(), "%s", message.c_str());
    };
  callbacks.log_info = [this](const std::string & message) {
      RCLCPP_INFO(this->get_logger(), "%s", message.c_str());
    };
  callbacks.log_warn = [this](const std::string & message) {
      RCLCPP_WARN(this->get_logger(), "%s", message.c_str());
    };
  callbacks.log_error = [this](const std::string & message) {
      RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
    };
  core_ = std::make_unique<FrontierExplorerCore>(params_, callbacks);
  runtime_state_ = RuntimeState::COLD_IDLE;
  if (!autostart_) {
    core_->stop_exploration_session("Frontier exploration initialized in cold idle mode");
  } else {
    startExplorationRuntime();
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Frontier explorer initialized with autostart=%s, control_service_enabled=%s, map '%s', global costmap '%s', local costmap '%s', frontier action '%s'",
    autostart_ ? "true" : "false",
    control_service_enabled_ ? "true" : "false",
    params_.map_topic.c_str(),
    params_.costmap_topic.c_str(),
    params_.local_costmap_topic.c_str(),
    params_.navigate_to_pose_action_name.c_str());
  RCLCPP_INFO(
    this->get_logger(),
    "Decision-map config: optimization=%s, sigma_s=%.2f, sigma_r=%.2f, dilation_radius=%d, occ_threshold=%d, min_frontier_size_cells=%d, frontier_candidate_min_goal_distance_m=%.2f, debug_outputs=%s",
    frontierMapOptimizationEnabled() ? "true" : "false",
    params_.sigma_s,
    params_.sigma_r,
    params_.dilation_kernel_radius_cells,
    params_.occ_threshold,
    params_.min_frontier_size_cells,
    params_.frontier_candidate_min_goal_distance_m,
    debugOutputsEnabled() ? "debug-log-level" : "disabled");
  RCLCPP_INFO(
    this->get_logger(),
    "MRTSP config: solver='%s', dp_candidate_limit=%zu, dp_planning_horizon=%zu, sensor_effective_range_m=%.2f, weight_distance_wd=%.2f, weight_gain_ws=%.2f, max_linear_speed_vmax=%.2f, max_angular_speed_wmax=%.2f",
    core_->params.mrtsp_solver.c_str(),
    core_->params.dp_solver_candidate_limit,
    core_->params.dp_planning_horizon,
    params_.sensor_effective_range_m,
    params_.weight_distance_wd,
    params_.weight_gain_ws,
    params_.max_linear_speed_vmax,
    params_.max_angular_speed_wmax);
  RCLCPP_INFO(
    this->get_logger(),
    "Using post-goal settle config: enabled=%s, post_goal_min_settle=%.2fs, map_processing_rate_hz=%.2f, all_frontiers_suppressed_behavior=%s",
    params_.post_goal_settle_enabled ? "true" : "false",
    params_.post_goal_min_settle,
    params_.map_processing_rate_hz,
    params_.all_frontiers_suppressed_behavior.c_str());
  RCLCPP_INFO(
    this->get_logger(),
    "QoS config: map=[durability=%s,reliability=%s,depth=%zu], "
    "costmap=[durability=volatile,reliability=%s,depth=%zu], "
    "local_costmap=[durability=volatile,reliability=%s,depth=%zu%s%s]",
    durability_policy_to_string(topic_qos_profiles_.map_durability).c_str(),
    reliability_policy_to_string(topic_qos_profiles_.map_reliability).c_str(),
    topic_qos_profiles_.map_depth,
    reliability_policy_to_string(topic_qos_profiles_.costmap_reliability).c_str(),
    topic_qos_profiles_.costmap_depth,
    reliability_policy_to_string(topic_qos_profiles_.local_costmap_reliability).c_str(),
    topic_qos_profiles_.local_costmap_depth,
    topic_qos_profiles_.local_costmap_reliability_inherited ? " (inherit reliability)" : "",
    topic_qos_profiles_.local_costmap_depth_inherited ? " (inherit depth)" : "");
  if (completion_event_config_.enabled) {
    RCLCPP_INFO(
      this->get_logger(),
      "Completion event enabled: topic='%s'",
      completion_event_config_.topic.c_str());
  }
  if (!autostart_ && control_service_) {
    RCLCPP_INFO(
      this->get_logger(),
      "Explorer is in cold idle. Send a start request via the '%s' service or use "
      "'frontier_exploration_ctl start' or "
      "'ros2 run frontier_exploration_ros2 frontier_exploration_ctl start'.",
      control_service_->get_service_name());
  }
  if (params_.frontier_suppression_enabled) {
    RCLCPP_INFO(
      this->get_logger(),
      "Frontier suppression enabled: threshold=%d, base=%.2fm, expansion=%.2fm, timeout=%.2fs, no_progress_timeout=%.2fs, startup_grace=%.2fs, max_attempts=%d, max_regions=%d",
      params_.frontier_suppression_attempt_threshold,
      params_.frontier_suppression_base_size_m,
      params_.frontier_suppression_expansion_size_m,
      params_.frontier_suppression_timeout_s,
      params_.frontier_suppression_no_progress_timeout_s,
      params_.frontier_suppression_startup_grace_period_s,
      params_.frontier_suppression_max_attempt_records,
      params_.frontier_suppression_max_regions);
  }
  if (candidate_export_enabled_) {
    RCLCPP_INFO(
      this->get_logger(),
      "TAG_CH2 candidate export enabled: topic='%s', QoS=reliable/volatile/depth=%zu, "
      "session='%s', source_revision='%s'",
      candidate_export_pub_->get_topic_name(),
      candidate_export_qos_depth_,
      params_.tag_ch2_candidate_export_session_id.c_str(),
      FRONTIER_EXPLORATION_SOURCE_REVISION);
  }
}

FrontierExplorerNode::~FrontierExplorerNode()
{
  if (core_) {
    core_->request_shutdown();
  }
}

bool FrontierExplorerNode::hasActiveExplorationSubscriptions() const
{
  return static_cast<bool>(map_sub_) &&
         static_cast<bool>(costmap_sub_) &&
         static_cast<bool>(local_costmap_sub_);
}

bool FrontierExplorerNode::hasControlService() const
{
  return static_cast<bool>(control_service_);
}

bool FrontierExplorerNode::quitRequested() const
{
  return quit_requested_;
}

void FrontierExplorerNode::createMapSubscription(rclcpp::DurabilityPolicy map_durability)
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    params_.map_topic,
    topic_qos_profiles_.make_map_qos(map_durability),
    std::bind(&FrontierExplorerNode::occupancyGridCallback, this, std::placeholders::_1));
  // Reassigning map_sub_ replaces previous subscription instance.
}

void FrontierExplorerNode::ensureMapProcessingTimer()
{
  if (params_.map_processing_rate_hz <= 0.0) {
    return;
  }

  if (!effective_map_processing_rate_hz_.has_value() || *effective_map_processing_rate_hz_ <= 0.0) {
    return;
  }

  if (map_processing_timer_) {
    return;
  }

  map_processing_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / *effective_map_processing_rate_hz_)),
    std::bind(&FrontierExplorerNode::mapProcessingTimerCallback, this));
}

void FrontierExplorerNode::resetMapProcessingCalibrationWindow()
{
  last_map_arrival_at_.reset();
  startup_map_interval_samples_s_.clear();
}

bool FrontierExplorerNode::maybeFinalizeMapProcessingRateEstimate()
{
  if (params_.map_processing_rate_hz <= 0.0) {
    return false;
  }

  if (effective_map_processing_rate_hz_.has_value()) {
    return false;
  }

  if (startup_map_interval_samples_s_.size() < kStartupMapRateSampleCount) {
    return false;
  }

  auto sorted_samples = startup_map_interval_samples_s_;
  const auto middle = sorted_samples.begin() + static_cast<std::ptrdiff_t>(sorted_samples.size() / 2U);
  std::nth_element(sorted_samples.begin(), middle, sorted_samples.end());
  const double median_interval_s = *middle;
  const auto [min_it, max_it] = std::minmax_element(sorted_samples.begin(), sorted_samples.end());
  const bool invalid_interval = median_interval_s <= 0.0 || !std::isfinite(median_interval_s);
  const bool unstable_samples =
    !invalid_interval &&
    *min_it > 0.0 &&
    ((*max_it - *min_it) / median_interval_s) > kStartupMapRateStabilityTolerance;

  if (invalid_interval || unstable_samples) {
    effective_map_processing_rate_hz_ = params_.map_processing_rate_hz;
    if (unstable_samples) {
      RCLCPP_WARN(
        this->get_logger(),
        "Startup /map timing samples were unstable; using configured map_processing_rate_hz=%.2f Hz",
        params_.map_processing_rate_hz);
    }
  } else {
    const double observed_hz = 1.0 / median_interval_s;
    const double capped_observed_hz = observed_hz >= 1.0 ? std::floor(observed_hz) : observed_hz;
    effective_map_processing_rate_hz_ = std::min(
      params_.map_processing_rate_hz,
      std::max(0.1, capped_observed_hz));
    RCLCPP_INFO(
      this->get_logger(),
      "Calibrated /map processing rate from startup samples: observed=%.2f Hz, configured=%.2f Hz, effective=%.2f Hz",
      observed_hz,
      params_.map_processing_rate_hz,
      *effective_map_processing_rate_hz_);
  }

  ensureMapProcessingTimer();
  return true;
}

void FrontierExplorerNode::startExplorationRuntime()
{
  completion_event_published_ = false;
  episode_frontier_exhausted_published_ = false;
  episode_event_seq_ = 0U;
  pending_quit_after_stop_ = false;
  quit_requested_ = false;
  runtime_state_ = RuntimeState::RUNNING;
  ensureDeferredShutdownTimerCanceled();
  ensureStopCompletionTimerCanceled();
  core_->start_exploration_session();
  publishControlState("start");
  publishEpisodeBoundaryEvent("EXPLORATION_STARTED");

  if (params_.frontier_suppression_enabled) {
    suppression_activation_logged_ = false;
    suppression_activation_at_ =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(params_.frontier_suppression_startup_grace_period_s));
    if (params_.frontier_suppression_startup_grace_period_s <= 0.0) {
      RCLCPP_INFO(
        this->get_logger(),
        "Frontier suppression startup grace period elapsed; suppression is now active");
      suppression_activation_logged_ = true;
    }
    ensureWatchdogTimer();
  }

  createMapSubscription(topic_qos_profiles_.map_durability);
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    params_.costmap_topic,
    topic_qos_profiles_.make_costmap_qos(),
    std::bind(&FrontierExplorerNode::costmapCallback, this, std::placeholders::_1));
  local_costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    params_.local_costmap_topic,
    topic_qos_profiles_.make_local_costmap_qos(),
    std::bind(&FrontierExplorerNode::localCostmapCallback, this, std::placeholders::_1));
  if (params_.map_processing_rate_hz > 0.0) {
    if (effective_map_processing_rate_hz_.has_value()) {
      ensureMapProcessingTimer();
    } else {
      resetMapProcessingCalibrationWindow();
    }
  }

  {
    std::lock_guard<std::mutex> lock(map_autodetect_mutex_);
    map_received_once_ = false;
    map_autodetect_complete_logged_ = false;
    if (map_qos_autodetect_on_startup_) {
      map_qos_autodetect_ = MapQosStartupAutodetect(true, topic_qos_profiles_.map_durability);
      map_autodetect_started_at_ = std::chrono::steady_clock::now();
    } else {
      map_qos_autodetect_.reset();
    }
  }

  if (map_qos_autodetect_on_startup_) {
    map_autodetect_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(map_qos_autodetect_timeout_s_)),
      std::bind(&FrontierExplorerNode::mapAutodetectTimeoutCallback, this));
    logMapAutodetectStart(topic_qos_profiles_.map_durability);
  }
}

void FrontierExplorerNode::ensureWatchdogTimer()
{
  if (!params_.frontier_suppression_enabled || suppression_watchdog_timer_) {
    return;
  }

  const double watchdog_period_s = std::clamp(
    params_.frontier_suppression_no_progress_timeout_s / 4.0,
    0.25,
    1.0);
  suppression_watchdog_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(watchdog_period_s)),
    std::bind(&FrontierExplorerNode::suppressionWatchdogCallback, this));
}

void FrontierExplorerNode::enterColdIdle()
{
  runtime_state_ = RuntimeState::COLD_IDLE;
  if (core_) {core_->set_tag_ch2_recovery_waiting(false);}
  map_sub_.reset();
  costmap_sub_.reset();
  local_costmap_sub_.reset();
  map_autodetect_timer_.reset();
  map_processing_timer_.reset();
  suppression_watchdog_timer_.reset();
  suppression_activation_logged_ = false;
  suppression_activation_at_.reset();
  {
    std::lock_guard<std::mutex> lock(map_autodetect_mutex_);
    map_qos_autodetect_.reset();
    map_received_once_ = false;
    map_autodetect_complete_logged_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(pending_map_mutex_);
    latest_pending_map_msg_.reset();
    pending_map_update_ = false;
  }
}

void FrontierExplorerNode::ensureControlTimerCanceled()
{
  if (control_timer_) {
    control_timer_->cancel();
    control_timer_.reset();
  }
  scheduled_control_request_.reset();
}

void FrontierExplorerNode::ensureStopCompletionTimerCanceled()
{
  if (stop_completion_timer_) {
    stop_completion_timer_->cancel();
    stop_completion_timer_.reset();
  }
}

void FrontierExplorerNode::ensureDeferredShutdownTimerCanceled()
{
  if (deferred_shutdown_timer_) {
    deferred_shutdown_timer_->cancel();
    deferred_shutdown_timer_.reset();
  }
}

uint8_t FrontierExplorerNode::controlState() const
{
  if (scheduled_control_request_.has_value()) {
    return scheduled_control_request_->action == srv::ControlExploration::Request::ACTION_START ?
           srv::ControlExploration::Request::STATE_START_SCHEDULED :
           srv::ControlExploration::Request::STATE_STOP_SCHEDULED;
  }

  switch (runtime_state_) {
    case RuntimeState::RUNNING:
      return srv::ControlExploration::Request::STATE_RUNNING;
    case RuntimeState::STOPPING:
      return srv::ControlExploration::Request::STATE_STOPPING;
    case RuntimeState::SHUTDOWN_PENDING:
      return srv::ControlExploration::Request::STATE_SHUTDOWN_PENDING;
    case RuntimeState::COLD_IDLE:
    default:
      return srv::ControlExploration::Request::STATE_IDLE;
  }
}

std::string FrontierExplorerNode::controlStateMessage() const
{
  switch (controlState()) {
    case srv::ControlExploration::Request::STATE_RUNNING:
      return "running";
    case srv::ControlExploration::Request::STATE_START_SCHEDULED:
      return "start scheduled";
    case srv::ControlExploration::Request::STATE_STOP_SCHEDULED:
      return "stop scheduled";
    case srv::ControlExploration::Request::STATE_STOPPING:
      return "stopping";
    case srv::ControlExploration::Request::STATE_SHUTDOWN_PENDING:
      return "shutdown pending";
    case srv::ControlExploration::Request::STATE_IDLE:
    default:
      return "idle";
  }
}

void FrontierExplorerNode::scheduleControlRequest(
  uint8_t action,
  double delay_seconds,
  bool quit_after_stop)
{
  ensureControlTimerCanceled();
  scheduled_control_request_ = ScheduledControlRequest{action, quit_after_stop};
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(delay_seconds)),
    std::bind(&FrontierExplorerNode::controlTimerCallback, this));
}

void FrontierExplorerNode::requestStopExplorationRuntime(
  bool quit_after_stop,
  const std::string & reason)
{
  ensureControlTimerCanceled();
  if (tag_ch2_recovery_timer_) {
    tag_ch2_recovery_timer_->cancel();
    tag_ch2_recovery_timer_.reset();
  }
  core_->set_tag_ch2_recovery_waiting(false);
  pending_quit_after_stop_ = quit_after_stop;
  latest_tag_ch2_source_indices_.clear();
  publishTagCh2DecisionCancel(msg::TagCh2DecisionCancel::REASON_STOP, reason);
  core_->stop_exploration_session(reason);
  publishFrontierMarkers({});

  if (core_->ready_for_shutdown()) {
    enterColdIdle();
    publishControlState("idle_after_stop_request");
    if (pending_quit_after_stop_) {
      runtime_state_ = RuntimeState::SHUTDOWN_PENDING;
      deferred_shutdown_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&FrontierExplorerNode::deferredShutdownCallback, this));
    }
    return;
  }

  runtime_state_ = RuntimeState::STOPPING;
  publishControlState(reason);
  stop_completion_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&FrontierExplorerNode::stopCompletionPollCallback, this));
}

void FrontierExplorerNode::handleControlRequest(
  const std::shared_ptr<srv::ControlExploration::Request> request,
  std::shared_ptr<srv::ControlExploration::Response> response)
{
  const double delay_seconds = static_cast<double>(request->delay_seconds);
  const bool start_is_scheduled =
    scheduled_control_request_.has_value() &&
    scheduled_control_request_->action == srv::ControlExploration::Request::ACTION_START;
  const bool stop_is_scheduled =
    scheduled_control_request_.has_value() &&
    scheduled_control_request_->action == srv::ControlExploration::Request::ACTION_STOP;
  if (delay_seconds < 0.0) {
    response->accepted = false;
    response->scheduled = false;
    response->state = controlState();
    response->message = "delay_seconds must be non-negative";
    return;
  }

  if (request->quit_after_stop && request->action != srv::ControlExploration::Request::ACTION_STOP) {
    response->accepted = false;
    response->scheduled = false;
    response->state = controlState();
    response->message = "quit_after_stop is only valid for stop requests";
    return;
  }

  if (
    request->action != srv::ControlExploration::Request::ACTION_START &&
    request->action != srv::ControlExploration::Request::ACTION_STOP)
  {
    response->accepted = false;
    response->scheduled = false;
    response->state = controlState();
    response->message = "Unsupported control action";
    return;
  }

  if (request->action == srv::ControlExploration::Request::ACTION_START) {
    if (delay_seconds <= 0.0) {
      // Immediate start is the strongest operator intent and should clear any stale timer.
      ensureControlTimerCanceled();
    }

    if (runtime_state_ == RuntimeState::RUNNING) {
      response->accepted = delay_seconds <= 0.0;
      response->scheduled = false;
      response->state = controlState();
      response->message = delay_seconds <= 0.0 && stop_is_scheduled ?
        "Exploration is already running; cleared scheduled stop" :
        delay_seconds <= 0.0 ?
        "Exploration is already running" :
        "Cannot schedule a future start while exploration is already running";
      return;
    }
    if (runtime_state_ == RuntimeState::STOPPING || runtime_state_ == RuntimeState::SHUTDOWN_PENDING) {
      response->accepted = false;
      response->scheduled = false;
      response->state = controlState();
      response->message = "Exploration is stopping or shutting down";
      return;
    }
    if (delay_seconds > 0.0) {
      scheduleControlRequest(request->action, delay_seconds, false);
      response->accepted = true;
      response->scheduled = true;
      response->state = controlState();
      response->message = "Scheduled exploration start";
      return;
    }

    startExplorationRuntime();
    response->accepted = true;
    response->scheduled = false;
    response->state = controlState();
    response->message = "Exploration started";
    return;
  }

  if (delay_seconds > 0.0) {
    if (runtime_state_ == RuntimeState::COLD_IDLE && !start_is_scheduled) {
      response->accepted = false;
      response->scheduled = false;
      response->state = controlState();
      response->message = "Cannot schedule a stop while exploration is idle";
      return;
    }

    scheduleControlRequest(request->action, delay_seconds, request->quit_after_stop);
    response->accepted = true;
    response->scheduled = true;
    response->state = controlState();
    response->message = "Scheduled exploration stop";
    return;
  }

  if (runtime_state_ == RuntimeState::SHUTDOWN_PENDING) {
    response->accepted = false;
    response->scheduled = false;
    response->state = controlState();
    response->message = "Shutdown is already pending";
    return;
  }

  requestStopExplorationRuntime(
    request->quit_after_stop,
    request->quit_after_stop ?
    "Stopping exploration and shutting down the node" :
    "Stopping exploration");
  response->accepted = true;
  response->scheduled = false;
  response->state = controlState();
  response->message = request->quit_after_stop ?
    "Stopping exploration and preparing node shutdown" :
    "Stopping exploration";
}

void FrontierExplorerNode::controlTimerCallback()
{
  if (!scheduled_control_request_.has_value()) {
    ensureControlTimerCanceled();
    return;
  }

  const ScheduledControlRequest scheduled_request = *scheduled_control_request_;
  ensureControlTimerCanceled();

  if (scheduled_request.action == srv::ControlExploration::Request::ACTION_START) {
    if (runtime_state_ == RuntimeState::COLD_IDLE) {
      startExplorationRuntime();
    }
    return;
  }

  if (runtime_state_ == RuntimeState::SHUTDOWN_PENDING) {
    return;
  }

  requestStopExplorationRuntime(
    scheduled_request.quit_after_stop,
    scheduled_request.quit_after_stop ?
    "Stopping exploration and shutting down the node" :
    "Stopping exploration");
}

void FrontierExplorerNode::stopCompletionPollCallback()
{
  if (!core_ || !core_->ready_for_shutdown()) {
    return;
  }

  ensureStopCompletionTimerCanceled();
  enterColdIdle();
  if (pending_quit_after_stop_) {
    runtime_state_ = RuntimeState::SHUTDOWN_PENDING;
    deferred_shutdown_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1),
      std::bind(&FrontierExplorerNode::deferredShutdownCallback, this));
    return;
  }

  runtime_state_ = RuntimeState::COLD_IDLE;
  publishControlState("idle_after_stop");
}

void FrontierExplorerNode::deferredShutdownCallback()
{
  ensureDeferredShutdownTimerCanceled();
  runtime_state_ = RuntimeState::SHUTDOWN_PENDING;
  quit_requested_ = true;
  publishControlState("shutdown_pending");
}

void FrontierExplorerNode::publishControlState(const std::string & reason)
{
  if (!control_state_pub_) {
    return;
  }
  std_msgs::msg::String message;
  message.data = std::string("{\"state\":\"") + controlStateMessage() +
    "\",\"state_code\":" + std::to_string(controlState()) +
    ",\"reason\":\"" + reason + "\"}";
  control_state_pub_->publish(message);
  RCLCPP_INFO(this->get_logger(), "CONTROL_STATE %s", message.data.c_str());
}

void FrontierExplorerNode::mapAutodetectTimeoutCallback()
{
  if (runtime_state_ != RuntimeState::RUNNING) {
    return;
  }

  // Work in two phases:
  //   1) Decide state transition under lock.
  //   2) Perform ROS side effects (re-subscribe / log) outside lock.
  std::optional<rclcpp::DurabilityPolicy> switched_durability;
  bool should_log_failed_completion = false;
  rclcpp::DurabilityPolicy selected_durability = topic_qos_profiles_.map_durability;

  {
    std::lock_guard<std::mutex> lock(map_autodetect_mutex_);
    if (
      !map_qos_autodetect_.has_value() ||
      map_autodetect_complete_logged_ ||
      !map_qos_autodetect_->active() ||
      map_received_once_)
    {
      return;
    }

    switched_durability = map_qos_autodetect_->on_timeout();
    // Read active durability after transition so logs and subscription stay consistent.
    selected_durability = map_qos_autodetect_->active_durability();
    if (!switched_durability.has_value() && !map_qos_autodetect_->active()) {
      // No more fallback attempts remain; emit terminal failed completion once.
      map_autodetect_complete_logged_ = true;
      should_log_failed_completion = true;
    }
  }

  if (switched_durability.has_value()) {
    // Re-create map subscription with fallback durability for the second and final attempt.
    createMapSubscription(*switched_durability);
    logMapAutodetectSwitch(*switched_durability);
    return;
  }

  if (should_log_failed_completion) {
    if (map_autodetect_timer_) {
      // Cancel timer after terminal state to keep autodetect strictly startup-only.
      map_autodetect_timer_->cancel();
    }
    logMapAutodetectComplete("failed", selected_durability);
  }
}

void FrontierExplorerNode::logMapAutodetectStart(rclcpp::DurabilityPolicy selected_durability)
{
  if (!map_qos_autodetect_on_startup_) {
    return;
  }
  // One-shot startup marker for log filtering.
  RCLCPP_INFO(
    this->get_logger(),
    "[qos-autodetect] START selected=%s timeout=%.2fs",
    durability_policy_to_string(selected_durability).c_str(),
    map_qos_autodetect_timeout_s_);
}

void FrontierExplorerNode::logMapAutodetectSwitch(rclcpp::DurabilityPolicy selected_durability)
{
  if (!map_qos_autodetect_on_startup_) {
    return;
  }
  // Warn-level by design: initial durability did not match publisher QoS.
  RCLCPP_WARN(
    this->get_logger(),
    "[qos-autodetect] SWITCH selected=%s elapsed=%.2fs",
    durability_policy_to_string(selected_durability).c_str(),
    mapAutodetectElapsedSeconds());
}

void FrontierExplorerNode::logMapAutodetectComplete(
  const std::string & result,
  rclcpp::DurabilityPolicy selected_durability)
{
  if (!map_qos_autodetect_on_startup_) {
    return;
  }
  const std::string selected = durability_policy_to_string(selected_durability);
  const double elapsed = mapAutodetectElapsedSeconds();
  if (result == "failed") {
    // Failed means neither initial nor fallback durability received map within timeout windows.
    RCLCPP_WARN(
      this->get_logger(),
      "[qos-autodetect] COMPLETE result=%s selected=%s elapsed=%.2fs",
      result.c_str(),
      selected.c_str(),
      elapsed);
    return;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "[qos-autodetect] COMPLETE result=%s selected=%s elapsed=%.2fs",
    result.c_str(),
    selected.c_str(),
    elapsed);
}

double FrontierExplorerNode::mapAutodetectElapsedSeconds() const
{
  if (!map_qos_autodetect_on_startup_) {
    return 0.0;
  }
  // Steady clock keeps elapsed time robust against ROS/system clock jumps.
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now() - map_autodetect_started_at_).count();
}

void FrontierExplorerNode::mapProcessingTimerCallback()
{
  if (runtime_state_ != RuntimeState::RUNNING || !core_) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(pending_map_mutex_);
    pending_map_update_ = false;
    latest_pending_map_msg_.reset();
  }

  core_->processPendingMapUpdate();
}

void FrontierExplorerNode::suppressionWatchdogCallback()
{
  if (runtime_state_ != RuntimeState::RUNNING) {
    return;
  }

  if (
    !suppression_activation_logged_ &&
    suppression_activation_at_.has_value() &&
    std::chrono::steady_clock::now() >= *suppression_activation_at_)
  {
    RCLCPP_INFO(this->get_logger(), "Frontier suppression startup grace period elapsed; suppression is now active");
    suppression_activation_logged_ = true;
  }

  if (core_) {
    core_->evaluate_active_goal_progress_timeout();
  }
}

void FrontierExplorerNode::occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  if (runtime_state_ != RuntimeState::RUNNING) {
    return;
  }

  bool should_log_complete = false;
  std::string complete_result;
  rclcpp::DurabilityPolicy selected_durability = topic_qos_profiles_.map_durability;

  {
    std::lock_guard<std::mutex> lock(map_autodetect_mutex_);
    if (!map_received_once_) {
      // Autodetect is startup-only; first valid map finalizes the selected durability.
      map_received_once_ = true;
      if (map_qos_autodetect_.has_value() && !map_autodetect_complete_logged_) {
        complete_result = map_qos_autodetect_->fallback_attempted() ? "fallback" : "initial";
        selected_durability = map_qos_autodetect_->active_durability();
        map_qos_autodetect_->on_map_received();
        map_autodetect_complete_logged_ = true;
        should_log_complete = true;
      }
    }
  }

  if (should_log_complete && map_autodetect_timer_) {
    // COMPLETE log is emitted exactly once when first map is accepted.
    map_autodetect_timer_->cancel();
    logMapAutodetectComplete(complete_result, selected_durability);
  }

  // Offline evidence only; reference/ground-truth maps never enter the policy.
  const auto endgame_directory = this->get_parameter("ours_endgame_evidence_directory").as_string();
  if (params_.ours_endgame_policy_mode != "off" && !endgame_directory.empty()) {
    const auto destination = endgame_directory + "/ours_endgame_last_occupancy.json";
    if (!persist_endgame_map(destination, *msg)) {
      RCLCPP_ERROR(this->get_logger(), "ENDGAME_MAP_EVIDENCE_WRITE_FAILED");
    }
  }
  const OccupancyGrid2d map_msg(msg);
  if (params_.map_processing_rate_hz <= 0.0) {
    core_->occupancyGridCallback(map_msg);
    return;
  }

  const auto arrival_at = std::chrono::steady_clock::now();
  if (!effective_map_processing_rate_hz_.has_value()) {
    if (last_map_arrival_at_.has_value()) {
      const double interval_s = std::chrono::duration<double>(arrival_at - *last_map_arrival_at_).count();
      if (interval_s > 0.0) {
        startup_map_interval_samples_s_.push_back(interval_s);
      }
    }
    last_map_arrival_at_ = arrival_at;
  }

  {
    std::lock_guard<std::mutex> lock(pending_map_mutex_);
    latest_pending_map_msg_ = msg;
    pending_map_update_ = true;
  }

  core_->ingestRawMapUpdate(map_msg);
  maybeFinalizeMapProcessingRateEstimate();
  //   core_->handleUrgentRawMapUpdateForActiveGoal();
  // if (maybeFinalizeMapProcessingRateEstimate()) {
  //   mapProcessingTimerCallback();
  // }
}

void FrontierExplorerNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  if (runtime_state_ != RuntimeState::RUNNING) {
    return;
  }
  core_->costmapCallback(OccupancyGrid2d(msg));
}

void FrontierExplorerNode::localCostmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  if (runtime_state_ != RuntimeState::RUNNING) {
    return;
  }
  core_->localCostmapCallback(OccupancyGrid2d(msg));
}

void FrontierExplorerNode::publishCompletionEvent()
{
  if (!completion_event_config_.enabled || !completion_event_pub_) {
    // Completion publishing stays dormant unless explicitly configured.
    return;
  }
  if (completion_event_published_) {
    // Frontier exhaustion may be observed repeatedly while the node remains alive.
    return;
  }

  completion_event_published_ = true;
  completion_event_pub_->publish(std_msgs::msg::Empty{});
  RCLCPP_INFO(
    this->get_logger(),
    "Published exploration completion event on '%s'",
    completion_event_config_.topic.c_str());
}

bool FrontierExplorerNode::publishEpisodeBoundaryEvent(
  const std::string & event, std::optional<int> dispatch_id,
  const std::string & goal_uuid, std::optional<int> terminal_status)
{
  if (!episode_observation_enabled_ || !episode_boundary_event_pub_) {
    return false;
  }
  const auto sim_time_ns = this->get_clock()->now().nanoseconds();
  if (sim_time_ns <= 0) {
    RCLCPP_WARN(this->get_logger(),
      "Episode boundary event '%s' not published because ROS simulation time is not initialized",
      event.c_str());
    return false;
  }
  std::ostringstream payload;
  payload << "{\"schema\":\"tag_ch2_episode_boundary_event_v1\","
    << "\"episode_id\":\"" << json_escape(episode_observation_id_) << "\","
    << "\"event_seq\":" << (++episode_event_seq_) << ","
    << "\"event\":\"" << json_escape(event) << "\","
    << "\"clock_domain\":\"ROS_SIM_TIME\","
    << "\"sim_time_ns\":" << sim_time_ns;
  if (dispatch_id) {
    payload << ",\"dispatch_id\":" << *dispatch_id;
  } else {
    payload << ",\"dispatch_id\":null";
  }
  if (!goal_uuid.empty()) {
    payload << ",\"goal_uuid\":\"" << json_escape(goal_uuid) << "\"";
  } else {
    payload << ",\"goal_uuid\":null";
  }
  if (terminal_status) {
    payload << ",\"terminal_status\":" << *terminal_status;
  } else {
    payload << ",\"terminal_status\":null";
  }
  payload << '}';
  std_msgs::msg::String message;
  message.data = payload.str();
  episode_boundary_event_pub_->publish(message);
  RCLCPP_INFO(this->get_logger(), "Published episode boundary event: %s", message.data.c_str());
  return true;
}

std::optional<geometry_msgs::msg::Pose> FrontierExplorerNode::getCurrentPose()
{
  try {
    // Bounded TF lookup keeps scheduler responsive under frame delays.
    const auto transform = tf_buffer_->lookupTransform(
      params_.global_frame,
      params_.robot_base_frame,
      tf2::TimePointZero,
      tf2::durationFromSec(0.5));

    geometry_msgs::msg::Pose pose;
    // Convert transform directly to pose used by frontier/core decisions.
    pose.position.x = transform.transform.translation.x;
    pose.position.y = transform.transform.translation.y;
    pose.position.z = transform.transform.translation.z;
    pose.orientation = transform.transform.rotation;
    last_robot_pose_metadata_ = FrontierRobotPoseMetadata{
      transform.header.frame_id,
      static_cast<std::int64_t>(transform.header.stamp.sec) * 1000000000LL +
      transform.header.stamp.nanosec,
      "tf2 latest available transform " + params_.global_frame + "<-" +
      params_.robot_base_frame};
    return pose;
  } catch (const tf2::TransformException & exc) {
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    const int64_t throttle_ns = static_cast<int64_t>(tf_warning_throttle_seconds_ * 1e9);
    if (!last_tf_warning_time_ns_.has_value() || now_ns - *last_tf_warning_time_ns_ >= throttle_ns) {
      // Throttle repeated TF warnings during map startup or transient frame drops.
      last_tf_warning_time_ns_ = now_ns;
      RCLCPP_WARN(
        this->get_logger(),
        "Could not transform %s -> %s: %s",
        params_.robot_base_frame.c_str(),
        params_.global_frame.c_str(),
        exc.what());
    }
    return std::nullopt;
  }
}

void FrontierExplorerNode::publishFrontierMarkers(const FrontierSequence & frontiers)
{
  visualization_msgs::msg::MarkerArray marker_array;

  visualization_msgs::msg::Marker clear_marker;
  // Always clear previous marker namespace first to avoid stale points in RViz.
  clear_marker.header.frame_id = params_.global_frame;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  if (!frontiers.empty()) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = params_.global_frame;
    marker.ns = "frontier_frontiers_primitive";
    marker.id = 0;
    // POINTS renders as screen-aligned squares in RViz, matching the MRTSP reference package.
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = params_.frontier_marker_scale;
    marker.scale.y = params_.frontier_marker_scale;
    marker.color.a = 1.0;
    marker.color.r = 0.15;
    marker.color.g = 0.9;
    marker.color.b = 0.2;
    // Color/namespace choices stay stable for predictable RViz overlays and MRTSP parity.

    for (const auto & frontier : frontiers) {
      // Marker position reflects selected goal point for each frontier entry.
      const auto [frontier_x, frontier_y] = frontier_position(frontier);
      geometry_msgs::msg::Point point;
      point.x = frontier_x;
      point.y = frontier_y;
      point.z = 0.0;
      marker.points.push_back(point);
    }

    marker_array.markers.push_back(marker);
  }

  frontier_marker_pub_->publish(marker_array);
}

void FrontierExplorerNode::publishSelectedFrontierPose(const geometry_msgs::msg::PoseStamped & pose)
{
  if (!debugOutputsEnabled() || !selected_frontier_pub_) {
    return;
  }
  selected_frontier_pub_->publish(pose);
}

void FrontierExplorerNode::publishOptimizedMap(const nav_msgs::msg::OccupancyGrid & map_msg)
{
  if (!debugOutputsEnabled() || !optimized_map_pub_) {
    return;
  }
  optimized_map_pub_->publish(map_msg);
}

void FrontierExplorerNode::publishCandidateBatch(
  const FrontierDecisionBatchObservation & observation)
{
  if (!candidate_export_enabled_ || !candidate_export_pub_) {
    return;
  }
  auto message = to_ros_message(observation, FRONTIER_EXPLORATION_SOURCE_REVISION);
  latest_tag_ch2_batch_ = message;
  candidate_export_pub_->publish(message);
}

bool FrontierExplorerNode::requestTagCh2Decision(
  std::uint64_t decision_id, const geometry_msgs::msg::Pose & pose,
  const FrontierSequence & sequence)
{
  if (tag_ch2_decision_request_count_ >= tag_ch2_max_decision_requests_) {
    RCLCPP_WARN(this->get_logger(), "TAG_CH2 decision request budget exhausted; stopping exploration");
    if (core_) {core_->stop_exploration_session("TAG_CH2 decision budget exhausted");}
    return false;
  }
  if (!tag_ch2_decision_request_pub_ || !latest_tag_ch2_batch_ || sequence.empty()) {
    return false;
  }
  const auto & batch = *latest_tag_ch2_batch_;
  msg::TagCh2DecisionRequest request;
  request.session_id = batch.session_id;
  request.decision_id = decision_id;
  request.batch_id = batch.batch_id;
  request.source_revision = batch.source_revision;
  request.parameter_fingerprint = batch.parameters.fingerprint_fnv1a64;
  request.robot_pose = pose;
  request.batch = batch;
  request.candidates = batch.candidates;
  request.source_indices.reserve(sequence.size());
  for (const auto & frontier : sequence) {
    std::optional<std::uint32_t> matched;
    for (const auto & candidate : batch.candidates) {
      const bool same_cell = candidate.center_cell_x == frontier.center_cell.first &&
        candidate.center_cell_y == frontier.center_cell.second;
      const bool same_goal = !frontier.goal_point ||
        (candidate.has_goal_point &&
        std::abs(candidate.goal_point.x - frontier.goal_point->first) < 1.0e-6 &&
        std::abs(candidate.goal_point.y - frontier.goal_point->second) < 1.0e-6);
      if (same_cell && same_goal) {
        matched = candidate.source_index;
        break;
      }
    }
    if (!matched) {
      RCLCPP_WARN(this->get_logger(), "Unable to bind TAG_CH2 sequence candidate to exported source index");
      return false;
    }
    request.source_indices.push_back(*matched);
  }
  // Retain the exact source-index mapping for the in-flight request.  A
  // result is accepted only when its sequence slot resolves to the same
  // frozen candidate source index; validity of each index alone is not
  // sufficient.
  latest_tag_ch2_source_indices_ = request.source_indices;
  request.request_mode = core_ && core_->tag_ch2_baseline_fallback_pending() ?
    msg::TagCh2DecisionRequest::REQUEST_MODE_BASELINE_FALLBACK :
    msg::TagCh2DecisionRequest::REQUEST_MODE_REFINEMENT;
  tag_ch2_decision_request_pub_->publish(request);
  ++tag_ch2_decision_request_count_;
  return true;
}

void FrontierExplorerNode::receiveTagCh2DecisionResult(
  const msg::TagCh2DecisionResult::ConstSharedPtr message)
{
  if (!message || !core_ || !latest_tag_ch2_batch_ ||
    message->session_id != latest_tag_ch2_batch_->session_id ||
    message->batch_id != latest_tag_ch2_batch_->batch_id ||
    message->decision_id != core_->tag_ch2_active_decision_id())
  {
    RCLCPP_WARN(this->get_logger(), "Ignoring TAG_CH2 result with stale request identity");
    return;
  }
  if (!message->query_cleanup_confirmed) {
    RCLCPP_ERROR(this->get_logger(),
      "TAG_CH2 result for current request has unconfirmed query cleanup; entering SAFETY_BLOCKED");
    core_->stop_exploration_session("SAFETY_BLOCKED_QUERY_CLEANUP_UNCONFIRMED");
    return;
  }
  const bool restart_required =
    message->status == msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED;
  if (message->lightweight_noncertified_estimate) {
    RCLCPP_INFO(get_logger(), "LIGHTWEIGHT_NONCERTIFIED_ESTIMATE decision=%lu matrix=%lu cleanup=%s",
      static_cast<unsigned long>(message->decision_id),
      static_cast<unsigned long>(message->matrix_revision),
      message->query_cleanup_confirmed ? "confirmed" : "unconfirmed");
  }
  const std::string status = message->status == msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED ?
    "ONLINE_SELECTED" : message->status == msg::TagCh2DecisionResult::STATUS_FALLBACK_SELECTED ?
    "FALLBACK_SELECTED" : "NO_VALID_DECISION";
  if (message->status != msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED &&
    message->status != msg::TagCh2DecisionResult::STATUS_FALLBACK_SELECTED) {
    const bool full_plancost = params_.tag_ch2_selection_strategy.rfind("FULL_PLANCOST_", 0U) == 0U;
    const bool typed_map_rebuild = full_plancost &&
      message->full_plancost_status == msg::TagCh2DecisionResult::FULL_STATUS_MAP_REBUILD_REQUIRED;
    const bool typed_safety_blocked = full_plancost &&
      message->full_plancost_status == msg::TagCh2DecisionResult::FULL_STATUS_SAFETY_BLOCKED;
    if (typed_safety_blocked) {
      RCLCPP_ERROR(get_logger(),
        "FULL_PLANCOST typed SAFETY_BLOCKED; stopping without recovery-text reinterpretation");
      core_->stop_exploration_session("SAFETY_BLOCKED");
      return;
    }
    const bool typed_unusable_partial_matrix =
      message->decision_reason_code == msg::TagCh2DecisionResult::REASON_PARTIAL_MATRIX_UNUSABLE;
    // Keep the legacy text prefix only as a backwards-compatible path for
    // older TAG_CH2 producers that do not populate the typed field.
    const bool legacy_unusable_partial_matrix =
      message->decision_reason_code == msg::TagCh2DecisionResult::REASON_UNSPECIFIED &&
      message->reason.rfind("PARTIAL_MATRIX_UNUSABLE:", 0U) == 0U;
    const bool unusable_partial_matrix =
      typed_unusable_partial_matrix || legacy_unusable_partial_matrix;
    if (full_plancost && unusable_partial_matrix && !message->baseline_fallback &&
      core_->tag_ch2_baseline_fallback_available()) {
      // A partial full-matrix result that cannot support an exact-K sequence
      // gets one explicit, separately audited baseline request. The fallback
      // still passes the normal live map/goal/endpoint gates in the core.
      core_->request_tag_ch2_baseline_fallback();
      core_->set_tag_ch2_recovery_waiting(true);
      RCLCPP_WARN(this->get_logger(),
        "FULL_PLANCOST partial matrix unusable; requesting explicit BASELINE_FALLBACK");
      publishTagCh2DecisionCancel(
        msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, message->reason);
      core_->cancel_tag_ch2_decision("PARTIAL_MATRIX_BASELINE_FALLBACK: " + message->reason);
      if (tag_ch2_recovery_timer_) {tag_ch2_recovery_timer_->cancel();}
      tag_ch2_recovery_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200), [this]() {
          if (tag_ch2_recovery_timer_) {tag_ch2_recovery_timer_->cancel();}
          if (core_ && runtime_state_ == RuntimeState::RUNNING) {
            core_->set_tag_ch2_recovery_waiting(false);
            core_->try_send_next_goal();
          }
        });
      return;
    }
    if (message->baseline_fallback) {
      core_->record_tag_ch2_nonrefresh_failure();
      core_->cancel_tag_ch2_decision("BASELINE_FALLBACK_FAILED");
      core_->stop_exploration_session("BASELINE_FALLBACK_FAILED");
      return;
    }
    // Only the typed result field opens the input-refresh path.  Terminal
    // stage/reason text is diagnostic and cannot grant recovery by itself.
    const bool input_refresh_reason_code =
      message->decision_reason_code == msg::TagCh2DecisionResult::REASON_CURRENCY_INPUT_REFRESH;
    const bool input_refresh = typed_map_rebuild || (message->recoverable_raw_cost_change &&
      (input_refresh_reason_code ||
      (restart_required || input_refresh_result_reason(message->reason))));
    if (!input_refresh) {
      core_->record_tag_ch2_nonrefresh_failure();
      publishTagCh2DecisionCancel(msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID,
        message->reason);
      core_->cancel_tag_ch2_decision(message->reason);
      return;
    }
    // Input refresh is a normal re-entry into the active TAG_CH2 strategy.
    // Baseline fallback is requested only by an explicit baseline request/result;
    // never infer it from an input-refresh result.
    core_->record_tag_ch2_input_refresh_failure();
    std::string limit_reason;
    if (core_->tag_ch2_input_refresh_budget_exhausted(&limit_reason)) {
      publishTagCh2DecisionCancel(msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID,
        message->reason);
      core_->cancel_tag_ch2_decision(message->reason);
      core_->stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:" + limit_reason);
      return;
    }
    core_->set_tag_ch2_recovery_waiting(true);
    publishTagCh2DecisionCancel(msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID,
      message->reason);
    core_->cancel_tag_ch2_decision("RECOVERABLE_DECISION_FAILURE: " + message->reason);
    if (tag_ch2_recovery_timer_) {tag_ch2_recovery_timer_->cancel();}
    tag_ch2_recovery_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(200), [this]() {
        if (tag_ch2_recovery_timer_) {tag_ch2_recovery_timer_->cancel();}
        if (core_ && runtime_state_ == RuntimeState::RUNNING) {
          core_->set_tag_ch2_recovery_waiting(false);
          core_->try_send_next_goal();
        }
      });
    return;
  }
  if (message->selected_sequence_index >= latest_tag_ch2_source_indices_.size() ||
    latest_tag_ch2_source_indices_.empty() ||
    latest_tag_ch2_source_indices_[message->selected_sequence_index] !=
    message->selected_source_index)
  {
    RCLCPP_WARN(this->get_logger(),
      "Rejecting TAG_CH2 result with source/sequence mapping mismatch");
    core_->record_tag_ch2_nonrefresh_failure();
    core_->cancel_tag_ch2_decision("SOURCE_SEQUENCE_MAPPING_MISMATCH");
    return;
  }
  const auto match = std::find_if(
    latest_tag_ch2_batch_->candidates.begin(), latest_tag_ch2_batch_->candidates.end(),
    [message](const auto & candidate) {
      return candidate.source_index == message->selected_source_index;
    });
  if (match == latest_tag_ch2_batch_->candidates.end() || !match->has_goal_point ||
    match->goal_point.x != message->selected_goal.pose.position.x ||
    match->goal_point.y != message->selected_goal.pose.position.y ||
    message->selected_goal.header.frame_id != latest_tag_ch2_batch_->header.frame_id ||
    !message->query_cleanup_confirmed) {
    RCLCPP_WARN(this->get_logger(), "Rejecting TAG_CH2 result with invalid frozen endpoint or cleanup state");
    core_->record_tag_ch2_nonrefresh_failure();
    core_->cancel_tag_ch2_decision("RESULT_ENDPOINT_OR_CLEANUP_MISMATCH");
    return;
  }
  if (params_.tag_ch2_selection_policy &&
    params_.tag_ch2_selection_policy->complete_selection(
      message->decision_id, message->selected_source_index, status, message->reason,
      message->selected_goal, message->selected_sequence_index))
  {
    return;
  }
  if (params_.tag_ch2_decision_mode == "tag_ch2_refinement" &&
    !tag_ch2_legacy_decision_path_enabled_) {
    // New TAG_CH2 production mode has one result owner.  A policy completion
    // that cannot bind the current request is rejected; it must not fall back
    // to the legacy direct-accept path and accidentally bypass policy routing.
    RCLCPP_WARN(this->get_logger(), "Rejecting TAG_CH2 result: policy completion was not accepted");
    core_->record_tag_ch2_nonrefresh_failure();
    core_->cancel_tag_ch2_decision("POLICY_COMPLETION_NOT_ACCEPTED");
    return;
  }
  if (!core_->accept_tag_ch2_decision(
      message->decision_id, message->selected_sequence_index, message->selected_goal,
      status, message->reason, message->session_id, message->batch_id,
      message->selected_source_index))
  {
    RCLCPP_WARN(this->get_logger(), "TAG_CH2 result rejected by core lifecycle gate");
  }
}

void FrontierExplorerNode::publishTagCh2DecisionCancel(
  std::uint8_t reason, const std::string & detail)
{
  if (!tag_ch2_decision_cancel_pub_ || !core_ || !latest_tag_ch2_batch_ ||
    !core_->tag_ch2_waiting_decision()) {
    return;
  }
  msg::TagCh2DecisionCancel message;
  message.session_id = latest_tag_ch2_batch_->session_id;
  message.batch_id = latest_tag_ch2_batch_->batch_id;
  message.decision_id = core_->tag_ch2_active_decision_id();
  message.reason = reason;
  tag_ch2_decision_cancel_pub_->publish(message);
  RCLCPP_WARN(this->get_logger(), "Published TAG_CH2 decision cancellation: %s", detail.c_str());
}

bool FrontierExplorerNode::frontierMapOptimizationEnabled() const
{
  return params_.frontier_map_optimization_enabled;
}

bool FrontierExplorerNode::debugOutputsEnabled() const
{
  return rcutils_logging_logger_is_enabled_for(
    this->get_logger().get_name(),
    RCUTILS_LOG_SEVERITY_DEBUG);
}

void FrontierExplorerNode::dispatchGoalRequest(const GoalDispatchRequest & request)
{
  if (navigate_submission_count_ >= tag_ch2_max_navigate_submissions_) {
    RCLCPP_WARN(this->get_logger(), "NavigateToPose submission budget exhausted; stopping exploration");
    if (core_) {core_->stop_exploration_session("NavigateToPose budget exhausted");}
    return;
  }
  ++navigate_submission_count_;
  if (request.tag_ch2_decision) {
    RCLCPP_INFO(this->get_logger(),
      "TAG_CH2 DECISION_ACCEPTED session=%s batch=%lu decision=%lu opportunity=%lu attempt=%zu "
      "sequence_index=%u source_index=%u dispatch_id=%d",
      request.tag_ch2_session_id.c_str(),
      static_cast<unsigned long>(request.tag_ch2_batch_id),
      static_cast<unsigned long>(request.tag_ch2_decision_id),
      static_cast<unsigned long>(request.tag_ch2_navigation_opportunity_id),
      request.tag_ch2_decision_attempt_index,
      request.tag_ch2_selected_sequence_index,
      request.tag_ch2_selected_source_index,
      request.dispatch_id);
  }
  NavigateToPose::Goal goal_request;
  // Core provides fully prepared pose/action metadata in request.
  goal_request.pose = request.goal_pose;

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = [this, dispatch_id = request.dispatch_id](
    std::shared_ptr<NavigateGoalHandle> goal_handle)
    {
      std::shared_ptr<GoalHandleInterface> wrapped_handle;
      bool accepted = static_cast<bool>(goal_handle);
      if (accepted) {
        const auto uuid = goal_uuid_string(goal_handle);
        navigate_goal_uuid_by_dispatch_[dispatch_id] = uuid;
        RCLCPP_INFO(this->get_logger(),
          "TAG_CH2 dispatch_id=%d NavigateToPose goal accepted goal_uuid=%s",
          dispatch_id, uuid.c_str());
        // Wrap Nav2 handle so core can request cancel through transport-agnostic interface.
        wrapped_handle = std::make_shared<NavigateGoalHandleAdapter>(
          goal_handle,
          [this](
            const std::shared_ptr<NavigateGoalHandle> & active_goal_handle,
            std::function<void(bool accepted, const std::string & error_message)> callback)
          {
            try {
              navigate_to_pose_client_->async_cancel_goal(
                active_goal_handle,
                [callback = std::move(callback)](
                  action_msgs::srv::CancelGoal::Response::SharedPtr response) mutable
                {
                  const bool accepted = response && !response->goals_canceling.empty();
                  callback(accepted, "");
                });
            } catch (const std::exception & exc) {
              callback(false, exc.what());
            }
          });
      }

      core_->goal_response_callback(
        dispatch_id,
        wrapped_handle,
        accepted,
        accepted ? "" : "Frontier goal was rejected");
    };

  options.feedback_callback = [this, dispatch_id = request.dispatch_id](
    std::shared_ptr<NavigateGoalHandle>,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
      if (!feedback) {
        return;
      }
      core_->feedback_callback(feedback->distance_remaining, dispatch_id);
    };

  options.result_callback = [this, dispatch_id = request.dispatch_id](
    const NavigateGoalHandle::WrappedResult & wrapped_result)
    {
      const int status = mapResultCodeToGoalStatus(wrapped_result.code);
      int error_code = 0;
      std::string error_msg;
      if (wrapped_result.result) {
        // Nav2 result payload may be absent for some transport/error paths.
        error_code = wrapped_result.result->error_code;
        error_msg = wrapped_result.result->error_msg;
      }

      core_->get_result_callback(
        dispatch_id,
        status,
        error_code,
        error_msg);
      const auto it = navigate_goal_uuid_by_dispatch_.find(dispatch_id);
      RCLCPP_INFO(this->get_logger(),
        "TAG_CH2 dispatch_id=%d NavigateToPose terminal_status=%d goal_uuid=%s",
        dispatch_id, status,
        it == navigate_goal_uuid_by_dispatch_.end() ? "UNAVAILABLE" : it->second.c_str());
    };

  try {
    navigate_to_pose_client_->async_send_goal(goal_request, options);
  } catch (const std::exception & exc) {
    core_->goal_response_callback(
      request.dispatch_id,
      nullptr,
      false,
      std::string("SUBMISSION_UNCERTAIN: Failed to send frontier goal: ") + exc.what());
  }
}

int FrontierExplorerNode::mapResultCodeToGoalStatus(rclcpp_action::ResultCode code)
{
  // Normalize transport-specific result codes into GoalStatus values expected by core.
  switch (code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      return action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
    case rclcpp_action::ResultCode::ABORTED:
      return action_msgs::msg::GoalStatus::STATUS_ABORTED;
    case rclcpp_action::ResultCode::CANCELED:
      return action_msgs::msg::GoalStatus::STATUS_CANCELED;
    case rclcpp_action::ResultCode::UNKNOWN:
    default:
      return action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
  }
}

}  // namespace frontier_exploration_ros2
