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

#pragma once

#include "frontier_exploration_ros2/navigation_progress.hpp"
#include "frontier_exploration_ros2/no_progress_memory.hpp"
#include <map>
#include <chrono>
#include <deque>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "frontier_exploration_ros2/frontier_suppression.hpp"
#include "frontier_exploration_ros2/frontier_candidate_export.hpp"
#include "frontier_exploration_ros2/frontier_policy.hpp"
#include "frontier_exploration_ros2/frontier_search.hpp"
#include "frontier_exploration_ros2/decision_map.hpp"
#include "frontier_exploration_ros2/mrtsp_ordering.hpp"
#include "frontier_exploration_ros2/frontier_types.hpp"
#include "frontier_exploration_ros2/frontier_selection_policy.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_decision_cancel.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_decision_result.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_frontier_batch.hpp"

namespace frontier_exploration_ros2
{

// Navigation task semantics are intentionally separate from goal source. Both
// Original MRTSP ("frontier") and TAG_CH2 ("tag_ch2_refinement") are frontier
// navigation tasks and therefore share settle, failure and progress policy;
// their source-specific identity remains in GoalDispatchRequest metadata.
inline bool is_frontier_navigation_goal_kind(const std::string & goal_kind)
{
  return goal_kind == "frontier" || goal_kind == "tag_ch2_refinement";
}

// Minimal adapter interface that allows core tests to mock action goal handles.
class GoalHandleInterface
{
public:
  virtual ~GoalHandleInterface() = default;
  virtual void cancel_goal_async(
    std::function<void(bool accepted, const std::string & error_message)> callback) = 0;
};

// Immutable payload sent from core to node when dispatching an action goal.
struct GoalDispatchRequest
{
  int dispatch_id{0};
  std::string action_name;
  std::string goal_kind;
  geometry_msgs::msg::PoseStamped goal_pose;
  std::optional<FrontierLike> frontier;
  FrontierSequence frontier_sequence;
  std::string description;
  bool tag_ch2_decision{false};
  std::string tag_ch2_session_id;
  std::uint64_t tag_ch2_batch_id{};
  std::uint64_t tag_ch2_decision_id{};
  std::uint64_t tag_ch2_navigation_opportunity_id{};
  std::size_t tag_ch2_decision_attempt_index{};
  std::uint32_t tag_ch2_selected_sequence_index{};
  std::uint32_t tag_ch2_selected_source_index{};
};

struct TagCh2DispatchContext
{
  std::string session_id;
  std::uint64_t batch_id{};
  std::uint64_t decision_id{};
  std::uint64_t navigation_opportunity_id{};
  std::size_t decision_attempt_index{};
  std::uint32_t selected_sequence_index{};
  std::uint32_t selected_source_index{};
};

// Runtime behavior knobs for frontier selection, goal updates, and settle policy.
struct FrontierExplorerCoreParams
{
  // Ours-only stopping policy. Units and frozen rationale are in the task report.
  std::string ours_endgame_policy_mode{"off"};
  int ours_endgame_max_candidates{2};
  double ours_endgame_max_reveal_m{0.5};
  double ours_endgame_min_distance_m{8.0};
  double ours_endgame_min_distance_gain_ratio{16.0};
  double ours_endgame_progress_window_s{30.0};
  double ours_endgame_min_motion_m{5.0};
  double ours_endgame_max_new_known_m2{0.25};
  double ours_endgame_max_unknown_m2{2.0};
  int ours_endgame_max_flood_cells{20000};
  double ours_endgame_max_map_gap_s{5.0};
  int ours_endgame_min_progress_samples{10};
  // Optional strategy implementation. When unset, the core installs the native
  // MRTSP adapter; TAG policies are migrated through the same contract later.
  std::shared_ptr<IFrontierSelectionPolicy> selection_policy;
  std::shared_ptr<IFrontierSelectionPolicy> tag_ch2_selection_policy;
  std::string map_topic{"map"};
  std::string costmap_topic{"global_costmap/costmap"};
  std::string local_costmap_topic{"local_costmap/costmap"};
  std::string navigate_to_pose_action_name{"navigate_to_pose"};
  std::string global_frame{"map"};
  std::string robot_base_frame{"base_footprint"};
  std::string frontier_marker_topic{"explore/frontiers"};
  std::string selected_frontier_topic{"explore/selected_frontier"};
  std::string optimized_map_topic{"explore/optimized_map"};
  double frontier_marker_scale{0.15};
  bool frontier_map_optimization_enabled{true};
  double sigma_s{2.0};
  double sigma_r{30.0};
  int dilation_kernel_radius_cells{1};
  double sensor_effective_range_m{1.5};
  double weight_distance_wd{1.0};
  double weight_gain_ws{1.0};
  double max_linear_speed_vmax{0.5};
  double max_angular_speed_wmax{1.0};
  // MRTSP can traverse its cost matrix greedily or with bounded dynamic programming.
  std::string mrtsp_solver{"dp"};
  // DP limits are algorithm-level controls for the MRTSP solver.
  std::size_t dp_solver_candidate_limit{15};
  std::size_t dp_planning_horizon{10};
  int occ_threshold{OCC_THRESHOLD};
  int min_frontier_size_cells{MIN_FRONTIER_SIZE};
  double frontier_candidate_min_goal_distance_m{0.0};
  double frontier_selection_min_distance{0.5};
  bool escape_enabled{false};
  double frontier_visit_tolerance{0.30};
  bool goal_preemption_enabled{false};
  bool goal_skip_on_blocked_goal{false};
  bool early_zero_recheck{false};
  double goal_preemption_min_interval_s{2.0};
  // LiDAR-model geometry used only by the visible-gain helper at the target pose.
  // Maximum ray length for the target-pose visibility estimate.
  double goal_preemption_lidar_range_m{12.0};
  // Angular coverage for the target-pose visibility estimate.
  double goal_preemption_lidar_fov_deg{360.0};
  // Angular sampling density for the target-pose ray-cast estimate.
  double goal_preemption_lidar_ray_step_deg{1.0};
  // Independent near-goal completion shortcut for revealed-preemption paths.
  double goal_preemption_complete_if_within_m{0.0};
  // Minimum occlusion-aware reveal length required to keep the current goal.
  double goal_preemption_lidar_min_reveal_length_m{0.5};
  // Optional heading correction for the target-pose sensor model.
  double goal_preemption_lidar_yaw_offset_deg{0.0};
  bool post_goal_settle_enabled{true};
  double post_goal_min_settle{0.80};
  double map_processing_rate_hz{1.0};
  bool return_to_start_on_complete{true};
  std::string all_frontiers_suppressed_behavior{"stay"};
  bool frontier_suppression_enabled{false};
  int frontier_suppression_attempt_threshold{3};
  double frontier_suppression_base_size_m{1.0};
  double frontier_suppression_expansion_size_m{0.5};
  double frontier_suppression_timeout_s{90.0};
  double frontier_suppression_no_progress_timeout_s{20.0};
  double frontier_suppression_progress_epsilon_m{0.05};
  double frontier_suppression_startup_grace_period_s{15.0};
  int frontier_suppression_max_attempt_records{256};
  int frontier_suppression_max_regions{64};
  // TAG_CH2 read-only observation is opt-in and never feeds data back to selection.
  bool tag_ch2_candidate_export_enabled{false};
  std::string tag_ch2_candidate_export_session_id{"UNSPECIFIED"};
  // Runner-owned episode identity.  This is independent of the candidate
  // export session and remains available when no decision was accepted.
  std::string tag_ch2_run_id{"NOT_AVAILABLE"};
  std::string tag_ch2_decision_mode{"original_mrtsp"};
  std::string tag_ch2_selection_strategy{"two_stage_ours"};
  bool tag_ch2_baseline_fallback_enabled{false};
  std::size_t tag_ch2_input_refresh_max_consecutive_failures{6U};
  double tag_ch2_input_refresh_max_wall_time_s{8.0};
};

// Host callbacks injected by the node wrapper (time, TF pose, action transport, logging).
struct FrontierExplorerCoreCallbacks
{
  std::function<int64_t()> now_ns;
  std::function<int64_t()> steady_now_ns;
  std::function<std::optional<geometry_msgs::msg::Pose>()> get_current_pose;
  std::function<std::optional<FrontierRobotPoseMetadata>()> get_current_pose_metadata;
  std::function<bool(double timeout_sec)> wait_for_action_server;
  std::function<void(const GoalDispatchRequest &)> dispatch_goal_request;
  std::function<void(const FrontierSequence &)> publish_frontier_markers;
  std::function<void(const geometry_msgs::msg::PoseStamped &)> publish_selected_frontier_pose;
  std::function<void(const nav_msgs::msg::OccupancyGrid &)> publish_optimized_map;
  std::function<void(const FrontierDecisionBatchObservation &)> publish_candidate_batch;
  std::function<bool(std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &)> request_tag_ch2_decision;
  std::function<void(std::uint8_t reason, const std::string & detail)> publish_tag_ch2_decision_cancel;
  std::function<void(std::chrono::milliseconds delay)> schedule_tag_ch2_recovery_timer;
  std::function<void()> cancel_tag_ch2_recovery_timer;
  std::function<void()> invalidate_tag_ch2_exported_batch;
  std::function<void(const std::string &)> on_endgame_evaluation;
  std::function<void(const std::string &, const nav_msgs::msg::OccupancyGrid &)> on_endgame_progress_reset;
  std::function<void(const std::string &)> on_endgame_progress_observation;
  std::function<void()> on_ours_satisficing_stop;
  // Completion hook lets the ROS-facing node trigger optional post-completion side effects.
  std::function<void()> on_exploration_complete;
  // Read-only observation hook; it must not influence navigation decisions.
  std::function<void(int dispatch_id)> on_return_to_start_succeeded;
  std::function<bool()> debug_outputs_enabled;
  std::function<void(const std::string &)> log_debug;
  std::function<void(const std::string &)> log_info;
  std::function<void(const std::string &)> log_warn;
  std::function<void(const std::string &)> log_error;
  std::function<FrontierSearchResult(
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)> frontier_search;
  std::function<std::optional<geometry_msgs::msg::TransformStamped>(
    const std::string &, const std::string &, int64_t)> lookup_grid_tf;
};

// Stateful exploration controller independent from ROS transport details.
class FrontierExplorerCore
{
public:
  explicit FrontierExplorerCore(
    FrontierExplorerCoreParams params,
    FrontierExplorerCoreCallbacks callbacks);

  void occupancyGridCallback(const OccupancyGrid2d & map_msg);
  void costmapCallback(const OccupancyGrid2d & map_msg);
  void localCostmapCallback(const OccupancyGrid2d & map_msg);
  void ingestRawMapUpdate(const OccupancyGrid2d & map_msg);
  void handleUrgentRawMapUpdateForActiveGoal();
  void processPendingMapUpdate();

  [[nodiscard]] bool frontier_map_optimization_enabled() const;
  [[nodiscard]] FrontierSearchOptions frontier_search_options() const;
  [[nodiscard]] DecisionMapConfig decision_map_config() const;
  void refresh_decision_map();
  FrontierSequence build_mrtsp_frontier_sequence(
    const FrontierSequence & frontiers,
    const geometry_msgs::msg::Pose & current_pose) const;

  void try_send_next_goal();
  bool requires_known_endpoint() const noexcept
  {
    return params.tag_ch2_decision_mode == "original_mrtsp" ||
           (params.tag_ch2_decision_mode == "tag_ch2_refinement" && is_full_plancost_strategy());
  }
  bool check_endpoint_deadline();
  void poll_completion_return();
  void wait_for_verified_endpoint(
    const std::string & reason, const FrontierSnapshot * snapshot = nullptr);
  void observe_endpoint_wait(const FrontierSnapshot & snapshot);
  bool endpoint_wait_idle() const;
  bool endpoint_log_due() const;

  // Recovery gate shared by every scheduler source (map/costmap/timer).
  // While set, no new decision or navigation goal may be requested.
  bool is_full_plancost_strategy() const noexcept
  {
    return params.tag_ch2_decision_mode == "tag_ch2_refinement" &&
           params.tag_ch2_selection_strategy.rfind("FULL_PLANCOST_", 0U) == 0U;
  }
  void set_tag_ch2_recovery_waiting(bool waiting) {tag_ch2_recovery_waiting_ = waiting; if (!waiting) {geometry_wake_pending_ = false;}}
  void request_tag_ch2_baseline_fallback()
  {
    if (!is_full_plancost_strategy()) {tag_ch2_baseline_fallback_pending_ = true;}
  }
  bool tag_ch2_baseline_fallback_pending() const
  {
    return !is_full_plancost_strategy() && tag_ch2_baseline_fallback_pending_;
  }
  bool tag_ch2_baseline_fallback_available() const
  {
    return !is_full_plancost_strategy() && params.tag_ch2_baseline_fallback_enabled &&
      !tag_ch2_baseline_fallback_pending_ && !tag_ch2_baseline_fallback_used_;
  }

  void handle_tag_ch2_decision_result(
    const msg::TagCh2DecisionResult & message,
    const std::optional<msg::TagCh2FrontierBatch> & active_batch,
    const std::vector<std::uint32_t> & expected_source_indices,
    bool legacy_decision_path_enabled = false);

  bool accept_tag_ch2_decision(
    std::uint64_t decision_id, std::uint32_t sequence_index,
    const geometry_msgs::msg::PoseStamped & goal_pose,
    const std::string & status, const std::string & reason,
    const std::string & session_id = {}, std::uint64_t batch_id = 0U,
    std::uint32_t selected_source_index = 0U);
  void cancel_tag_ch2_decision(const std::string & reason);
  void record_tag_ch2_input_refresh_failure();
  void record_tag_ch2_nonrefresh_failure() {++tag_ch2_nonrefresh_failure_count_;}
  // Legacy test/diagnostic accessor retained; production scheduling uses the
  // typed counters below.
  void record_tag_ch2_recovery_failure() {record_tag_ch2_nonrefresh_failure();}
  std::size_t tag_ch2_recovery_failure_count() const
  {return tag_ch2_nonrefresh_failure_count_;}
  std::size_t tag_ch2_input_refresh_failure_count() const
  {return tag_ch2_input_refresh_failure_count_;}
  bool tag_ch2_input_refresh_budget_exhausted(std::string * reason = nullptr) const;

  std::pair<double, double> frontier_position(const FrontierLike & frontier) const;
  std::pair<double, double> frontier_reference_point(const FrontierLike & frontier) const;
  int frontier_size(const FrontierLike & frontier) const;
  std::string describe_frontier(const FrontierLike & frontier) const;
  FrontierSignature frontier_signature(const FrontierSequence & frontiers) const;

  bool frontier_snapshot_matches(
    const std::optional<FrontierSnapshot> & snapshot,
    const std::pair<int, int> & robot_map_cell,
    double min_goal_distance) const;

  FrontierSnapshot get_frontier_snapshot(
    const geometry_msgs::msg::Pose & current_pose,
    double min_goal_distance);

  void start_post_goal_settle();
  void wait_for_next_map_refresh();
  void clear_post_goal_wait_state();
  bool post_goal_settle_ready() const;
  [[nodiscard]] bool active_frontier_goal_in_progress() const;

  FrontierSelectionResult select_frontier(
    const FrontierSequence & frontiers,
    const geometry_msgs::msg::Pose & current_pose) const;

  void record_start_pose(const geometry_msgs::msg::Pose & current_pose);

  bool are_frontiers_equivalent(
    const std::optional<FrontierLike> & first_frontier,
    const std::optional<FrontierLike> & second_frontier) const;

  bool frontier_exists_in_set(
    const std::optional<FrontierLike> & frontier,
    const FrontierSequence & frontiers) const;

  std::optional<std::string> active_endpoint_cost_status() const;

  std::optional<std::string> endpoint_cost_status(
    const std::pair<double, double> & point, const char * phase,
    uint64_t decision = 0, uint64_t batch = 0, bool * occupied = nullptr) const;

  using FeedbackPoint = std::pair<double, double>;
  std::map<FeedbackPoint, FeedbackPoint> blocked_endpoints_;
  NoProgressMemory no_progress_memory_;
  std::optional<int> no_progress_cancel_id_;
  struct EndpointWindow
  {
    bool valid{true};
    int64_t raw{0}, global{0}, last_pair{0};
    unsigned updates{0};
  };
  EndpointWindow endpoint_window_;
  bool frontier_terminal_verified_{false};
  std::optional<int64_t> all_blocked_since_ns_;
  int64_t blocked_last_log_ns_{0};
  uint64_t blocked_rounds_{0};
  std::string blocked_reason_;

  std::optional<std::string> frontier_cost_status(
    const std::optional<FrontierLike> & frontier) const;

  geometry_msgs::msg::PoseStamped build_goal_pose(
    const FrontierLike & target_frontier,
    const geometry_msgs::msg::Pose & current_pose) const;

  geometry_msgs::msg::PoseStamped build_dispatch_goal_pose(
    const FrontierLike & target_frontier,
    const geometry_msgs::msg::Pose & current_pose,
    bool bypass_min_distance_dispatch = false) const;

  std::vector<geometry_msgs::msg::PoseStamped> build_goal_pose_sequence(
    const FrontierSequence & target_frontiers,
    const geometry_msgs::msg::Pose & current_pose) const;

  FrontierSequence select_frontier_sequence(
    const FrontierSequence & frontiers,
    const geometry_msgs::msg::Pose & current_pose,
    const std::optional<FrontierLike> & initial_frontier) const;

  bool are_frontier_sequences_equivalent(
    const FrontierSequence & first_frontier_sequence,
    const FrontierSequence & second_frontier_sequence) const;

  void set_goal_state(GoalLifecycleState state);
  void mark_dispatch_state(int dispatch_id, GoalLifecycleState state);

  void reset_replacement_candidate_tracking();
  bool has_stable_replacement_candidate(const FrontierSequence & frontier_sequence);
  [[nodiscard]] std::optional<std::pair<double, double>> active_goal_target_point() const;
  FrontierLike frontier_with_goal_point(
    const FrontierLike & frontier,
    const std::pair<double, double> & goal_point) const;
  // Reprojects the active goal into a hypothetical sensor pose and estimates the
  // still-visible frontier length from there; nullopt means "fall back to snapshot logic".
  std::optional<double> active_goal_visible_reveal_length() const;

  void consider_preempt_active_goal(const std::string & trigger_source = "map");
  [[nodiscard]] std::shared_ptr<IFrontierSelectionPolicy> active_selection_policy() const;

  void request_frontier_reselection(
    const FrontierSequence & frontier_sequence,
    const geometry_msgs::msg::Pose & current_pose,
    const std::string & selection_mode,
    const std::string & reselection_reason,
    const std::string & goal_update_log_prefix = "Preempting active frontier goal");

  void request_active_goal_cancel(const std::string & reason);
  void issue_active_goal_cancel();
  void cancel_response_callback(
    int dispatch_id,
    bool cancel_accepted,
    const std::string & error_message = "");

  bool dispatch_pending_frontier_goal(
    const std::optional<geometry_msgs::msg::Pose> & current_pose = std::nullopt);

  void start_exploration_session();
  void stop_exploration_session(const std::string & reason = "Stopping exploration session");
  [[nodiscard]] bool ready_for_shutdown() const;

  bool evaluate_ours_endgame(const geometry_msgs::msg::Pose &, const FrontierSequence &);
  void observe_endgame_progress(const OccupancyGrid2d &);
  void request_completion_return(const geometry_msgs::msg::Pose &);
  struct EndgameProgressSample {int64_t stamp; double motion; double new_known;};
  std::deque<EndgameProgressSample> endgame_progress_;
  std::optional<OccupancyGrid2d> endgame_previous_map_;
  std::optional<geometry_msgs::msg::Pose> endgame_previous_pose_;
  double endgame_motion_{0.0}, endgame_new_known_{0.0};
  bool ours_satisficing_stop_latched_{false};
  bool ours_endgame_action_uncertain_{false};
  void handle_exploration_complete(const geometry_msgs::msg::Pose & current_pose);
  void handle_all_frontiers_suppressed(const geometry_msgs::msg::Pose & current_pose);
  void consider_cancel_suppressed_return_to_start();

  bool is_pose_within_xy_tolerance(
    const geometry_msgs::msg::Pose & current_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    double tolerance = 0.25) const;

  bool send_pose_goal(
    const geometry_msgs::msg::PoseStamped & goal_pose,
    const std::string & goal_kind,
    const std::optional<FrontierLike> & frontier,
    const FrontierSequence & frontier_sequence,
    const std::string & description, bool * rejected = nullptr);

  bool send_frontier_goal(
    const FrontierSequence & frontier_sequence,
    const geometry_msgs::msg::Pose & current_pose,
    const std::string & description,
    bool bypass_min_distance_dispatch = false, bool * rejected = nullptr);

  // Dispatch a TAG_CH2-selected frontier through the same goal construction
  // and safety path as Original MRTSP.  The decision result carries only a
  // frozen endpoint echo; the live frontier identity is authoritative here.
  bool send_selected_frontier_goal(
    const FrontierLike & frontier,
    const geometry_msgs::msg::Pose & current_pose,
    const std::string & status,
    const std::string & reason);

  void dispatch_goal_request(
    const std::string & action_name,
    const geometry_msgs::msg::PoseStamped & goal_pose,
    const std::string & goal_kind,
    const std::optional<FrontierLike> & frontier,
    const FrontierSequence & frontier_sequence,
    const std::string & description);

  void clear_active_goal_state();

  void goal_response_callback(
    int dispatch_id,
    const std::shared_ptr<GoalHandleInterface> & received_goal_handle,
    bool accepted,
    const std::string & error_message = "");

  void get_result_callback(
    int dispatch_id,
    int status,
    int error_code,
    const std::string & error_message,
    const std::string & exception_text = "");

  NavigationProgress navigation_progress_;
  void feedback_callback(double distance_remaining, int dispatch_id,
    NavigationProgress::Sample sample = {});
  bool evaluate_active_goal_progress_timeout();

  void publish_frontier_markers(const FrontierSequence & frontiers);

  void request_shutdown();

  static FrontierSequence to_frontier_sequence(
    const std::vector<FrontierCandidate> & frontiers);

  bool suppression_state_allocated() const
  {
    return static_cast<bool>(frontier_suppression_);
  }

  std::size_t suppression_attempt_count() const
  {
    return frontier_suppression_ ? frontier_suppression_->attempt_count() : 0U;
  }

  bool tag_ch2_waiting_decision() const {return tag_ch2_waiting_decision_;}
  std::uint64_t tag_ch2_active_decision_id() const {return tag_ch2_active_decision_id_;}

  std::size_t suppressed_region_count() const
  {
    return frontier_suppression_ ? frontier_suppression_->region_count() : 0U;
  }

  // Configuration and host integration hooks.
  FrontierExplorerCoreParams params;
  FrontierExplorerCoreCallbacks callbacks;

  // Latest map/costmap snapshots and monotonic generation counters.
  std::optional<OccupancyGrid2d> map;
  std::optional<OccupancyGrid2d> decision_map;
  std::optional<OccupancyGrid2d> endpoint_raw_map_;
  int endpoint_raw_generation_{-1};
  nav_msgs::msg::OccupancyGrid::SharedPtr decision_map_msg;
  DecisionMapWorkspace decision_map_workspace;
  std::optional<OccupancyGrid2d> costmap;
  std::optional<OccupancyGrid2d> local_costmap;
  int map_generation{0};
  int decision_map_generation{0};
  int costmap_generation{0};
  int local_costmap_generation{0};
  int decision_map_cache_hits{0};
  int decision_map_cache_misses{0};

  // Frontier snapshot cache keyed by decision/costmap generations + robot cell + min distance.
  std::optional<FrontierSnapshot> frontier_snapshot;
  int frontier_snapshot_cache_hits{0};
  int frontier_snapshot_cache_misses{0};
  double frontier_stats_log_throttle_seconds{2.0};
  std::optional<int64_t> last_frontier_stats_log_time_ns;

  struct RawFrontierDebugCacheEntry
  {
    int map_generation{0};
    int costmap_generation{0};
    int local_costmap_generation{0};
    std::pair<int, int> robot_map_cell{0, 0};
    double min_goal_distance{0.0};
    FrontierSearchOptions search_options;
    std::size_t frontier_count{0};
  };
  std::optional<RawFrontierDebugCacheEntry> raw_frontier_debug_cache;

  struct MrtspOrderCacheEntry
  {
    FrontierSignature frontier_signature;
    int pose_x_bucket{0};
    int pose_y_bucket{0};
    int yaw_bucket{0};
    double sensor_effective_range_m{0.0};
    double weight_distance_wd{0.0};
    double weight_gain_ws{0.0};
    double max_linear_speed_vmax{0.0};
    double max_angular_speed_wmax{0.0};
    // Solver settings are part of the order cache key because they can change the
    // selected sequence without any map, frontier, or robot-pose change.
    std::string mrtsp_solver;
    std::size_t dp_solver_candidate_limit{0};
    std::size_t dp_planning_horizon{0};
    FrontierSequence frontier_sequence;
  };
  std::optional<MrtspOrderCacheEntry> mrtsp_order_cache;
  int mrtsp_order_cache_hits{0};
  int mrtsp_order_cache_misses{0};

  // Active action/goal lifecycle state.
  std::shared_ptr<GoalHandleInterface> goal_handle;
  std::optional<geometry_msgs::msg::PoseStamped> start_pose;
  std::optional<geometry_msgs::msg::PoseStamped> active_goal_pose;
  std::optional<FrontierLike> active_goal_frontier;
  FrontierSequence active_goal_frontiers;
  std::string active_goal_kind;
  std::string active_action_name;
  std::optional<int64_t> active_goal_sent_time_ns;
  bool goal_in_progress{false};
  GoalLifecycleState goal_state{GoalLifecycleState::IDLE};
  bool exploration_enabled{true};
  int current_dispatch_id{0};
  std::unordered_map<int, GoalLifecycleState> dispatch_states;

  // Exploration completion/reporting flags.
  bool no_frontiers_reported{false};
  bool no_reachable_frontier_reported{false};
  bool all_frontiers_suppressed_reported{false};

  // Post-goal settle and map-refresh gating state.
  bool awaiting_map_refresh{false};
  bool post_goal_settle_active{false};
  std::optional<int64_t> post_goal_settle_started_at_ns;
  bool decision_map_dirty{false};
  bool pending_costmap_search_input_update{false};
  bool pending_local_costmap_search_input_update{false}; 

  // Escape and return-to-start behavior flags.
  // Natural exhaustion closes exploration for the rest of this session.
  bool completion_return_locked_{false};
  unsigned completion_return_retries_{0};
  std::optional<int64_t> completion_retry_at_ns_;
  bool return_to_start_started{false};
  bool return_to_start_completed{false};
  bool suppressed_return_to_start_started{false};

  // Preemption/cancel pipeline and pending replacement goal state.
  bool cancel_request_in_progress{false};
  std::optional<std::string> pending_cancel_reason;
  FrontierSequence pending_frontier_sequence;
  std::string pending_frontier_selection_mode;
  std::string pending_frontier_dispatch_context;
  std::optional<std::string> active_goal_blocked_reason;
  std::optional<FrontierLike> distance_completed_frontier;
  std::optional<int64_t> last_low_gain_reselection_time_ns;

  // Replacement frontier debouncing and marker deduplication state.
  std::optional<FrontierLike> replacement_candidate_frontier;
  int replacement_candidate_hits{0};
  struct ZeroProbe
  {
    int dispatch;
    int generation;
    int64_t time_ns;
    std::weak_ptr<GoalHandleInterface> handle;
    FrontierLike candidate;
  };
  bool first_unstable_seen_{false};
  std::optional<ZeroProbe> zero_probe_;
  int replacement_required_hits{2};
  std::optional<FrontierSignature> last_published_frontier_signature;
  std::unique_ptr<FrontierSuppression> frontier_suppression_;
  std::optional<int64_t> frontier_suppression_activation_ns_;

  // Monotonic only within tag_ch2_candidate_export_session_id.
  std::uint64_t candidate_export_next_batch_id{1U};
  std::uint64_t tag_ch2_last_exported_batch_id_{0U};
  bool tag_ch2_waiting_decision_{false};
  bool tag_ch2_recovery_waiting_{false};
  bool geometry_wake_pending_{false};
  int requested_map_generation_{0};
  uint64_t cost_receives_{0}, requested_cost_receives_{0};
  bool wake_geometry_if_ready();
  bool tag_ch2_baseline_fallback_pending_{false};
  bool tag_ch2_baseline_fallback_used_{false};
  std::uint64_t tag_ch2_decision_sequence_{0U};
  std::uint64_t selection_request_sequence_{0U};
  // Only the most recently issued selection request may affect dispatch.  This
  // gates synchronous and asynchronous policy callbacks alike.
  std::uint64_t active_selection_request_id_{0U};
  std::uint64_t tag_ch2_active_decision_id_{0U};
  FrontierSequence tag_ch2_pending_frontier_sequence_;
  // Request-time pose is a bounded fallback for transports whose TF callback
  // is temporarily unavailable at result delivery.  It is never used to
  // construct the endpoint; Explorer's unified builder still does that.
  std::optional<geometry_msgs::msg::Pose> tag_ch2_pending_robot_pose_;
  // Bounded attempts belong to a navigation opportunity, not to a decision
  // or batch identity. They reset only after a valid goal is dispatched or a
  // new exploration session starts.
  std::uint64_t tag_ch2_navigation_opportunity_id_{0U};
  std::size_t tag_ch2_decision_attempt_count_{0U};
  std::size_t tag_ch2_input_refresh_failure_count_{0U};
  std::size_t tag_ch2_nonrefresh_failure_count_{0U};
  std::optional<int64_t> tag_ch2_input_refresh_started_steady_ns_;
  bool tag_ch2_navigation_opportunity_active_{false};
  // Set after a TAG_CH2 preemption decision has been made and cleared only by
  // the trusted terminal callback of the old goal.  The next decision then
  // goes through the ordinary TAG request path, preserving one identity chain.
  bool tag_ch2_preemption_pending_{false};

  // Shutdown guard for callbacks racing during teardown.
  bool shutdown_requested{false};

private:
  struct SuppressionFilterMetadata
  {
    int64_t evaluated_at_ns{0};
    bool runtime_active{false};
    std::vector<std::size_t> retained_source_indices;
  };

  struct DispatchContext
  {
    std::string goal_kind;
    std::optional<FrontierLike> frontier;
    FrontierSequence frontier_sequence;
    std::string action_name;
    std::optional<TagCh2DispatchContext> tag_ch2;
  };

  std::unordered_map<int, DispatchContext> dispatch_contexts;
  std::optional<TagCh2DispatchContext> pending_tag_ch2_dispatch_context_;

  bool debug_outputs_enabled() const;
  void throttled_debug(const std::string & message);
  void log_frontier_snapshot_stats(
    const FrontierSequence & frontiers,
    double duration_ms,
    bool cache_hit);
  FrontierSuppression * ensure_frontier_suppression();
  bool suppression_enabled() const;
  bool suppression_runtime_active(int64_t now_ns) const;
  bool should_return_to_start_when_all_frontiers_suppressed() const;
  bool filter_no_progress(FrontierSequence & sequence, SuppressionFilterMetadata & metadata);
  bool apply_block_feedback(FrontierSequence & sequence, SuppressionFilterMetadata & metadata);
  FrontierSequence filter_frontiers_for_suppression(
    const FrontierSequence & frontiers,
    SuppressionFilterMetadata * metadata = nullptr);
  FrontierExportParameterSnapshot candidate_export_parameters() const;
  void observe_candidate_batch(
    FrontierDecisionExportEvent event,
    const FrontierSnapshot & snapshot,
    const FrontierSequence & filtered_frontiers,
    const geometry_msgs::msg::Pose & robot_pose,
    const SuppressionFilterMetadata & suppression_metadata) noexcept;
  double frontier_snapshot_min_goal_distance_for_pose(
    const geometry_msgs::msg::Pose & current_pose);
  void record_failed_frontier_attempt(const std::optional<FrontierLike> & frontier);
  void clear_active_goal_progress_state();
  void start_active_goal_progress_tracking();
  void commit_deferred_costmap_search_input_updates();
  void note_active_goal_progress(double distance_remaining);
  void reset_exploration_runtime_state(bool clear_maps);

  std::optional<DispatchContext> dispatch_context_for(int dispatch_id) const;
};

}  // namespace frontier_exploration_ros2
