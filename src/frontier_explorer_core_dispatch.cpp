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

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

#include "frontier_explorer_core_detail.hpp"

#include <action_msgs/msg/goal_status.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace frontier_exploration_ros2
{

namespace
{

bool transient_endpoint_input(const std::string & failure)
{
  return failure.find("LOCAL_TF_") == 0 || failure.find("LOCAL_GRID_") == 0 ||
         failure == "GLOBAL_GRID_INVALID" || failure == "GLOBAL_GRID_FRAME_INVALID";
}

std::string stop_reason_category(const std::string & reason)
{
  if (reason.rfind("EXPLORATION_RECOVERY_EXHAUSTED:", 0U) == 0U) {
    return "RECOVERY_BUDGET_EXHAUSTED";
  }
  if (reason == "PLANNER_RESOURCE_EXHAUSTED") {
    return "GLOBAL_BUDGET_EXHAUSTED";
  }
  if (reason == "BASELINE_FALLBACK_FAILED") {
    return "BASELINE_FALLBACK_FAILURE";
  }
  if (reason.rfind("SAFETY_BLOCKED", 0U) == 0U) {
    return "SAFETY_BLOCKED";
  }
  if (reason.rfind("ACTION_SUBMISSION_UNCERTAIN", 0U) == 0U) {
    return "ACTION_SUBMISSION_UNCERTAIN";
  }
  if (reason.rfind("Frontier exploration initialized", 0U) == 0U) {
    return "INITIALIZATION";
  }
  if (reason.rfind("NavigateToPose budget exhausted", 0U) == 0U ||
    reason.rfind("TAG_CH2 decision budget exhausted", 0U) == 0U)
  {
    return "GLOBAL_BUDGET_EXHAUSTED";
  }
  if (reason == "USER_STOP" || reason == "CONTROL_STOP" ||
    reason == "USER_OR_CONTROL_STOP" ||
    reason == "Stopping exploration" ||
    reason == "Stopping exploration and preparing node shutdown" ||
    reason == "Stopping exploration and shutting down the node") {
    return "USER_OR_CONTROL_STOP";
  }
  return "OTHER_STOP";
}

std::string quoted_event_value(const std::string & value)
{
  std::string result;
  result.reserve(value.size());
  for (const char character : value) {
    if (character == '\\' || character == '"') {
      result.push_back('\\');
    }
    result.push_back(character);
  }
  return result;
}

}  // namespace

std::shared_ptr<IFrontierSelectionPolicy> FrontierExplorerCore::active_selection_policy() const
{
  if (params.tag_ch2_decision_mode == "tag_ch2_refinement") {
    return params.tag_ch2_selection_policy;
  }
  return params.selection_policy;
}

void FrontierExplorerCore::record_tag_ch2_input_refresh_failure()
{
  if (!tag_ch2_input_refresh_started_steady_ns_) {
    tag_ch2_input_refresh_started_steady_ns_ = callbacks.steady_now_ns();
  }
  ++tag_ch2_input_refresh_failure_count_;
}

bool FrontierExplorerCore::tag_ch2_input_refresh_budget_exhausted(std::string * reason) const
{
  const bool count_exhausted = tag_ch2_input_refresh_failure_count_ >=
    params.tag_ch2_input_refresh_max_consecutive_failures;
  bool time_exhausted = false;
  if (tag_ch2_input_refresh_started_steady_ns_) {
    const auto elapsed_ns = callbacks.steady_now_ns() -
      *tag_ch2_input_refresh_started_steady_ns_;
    time_exhausted = elapsed_ns >= static_cast<int64_t>(
      params.tag_ch2_input_refresh_max_wall_time_s * 1.0e9);
  }
  if (reason) {
    if (count_exhausted) {
      *reason = "INPUT_REFRESH_COUNT_LIMIT";
    } else if (time_exhausted) {
      *reason = "INPUT_REFRESH_WALL_TIME_LIMIT";
    }
  }
  return count_exhausted || time_exhausted;
}

bool FrontierExplorerCore::endpoint_log_due() const
{
  return !all_blocked_since_ns_ || callbacks.steady_now_ns() - blocked_last_log_ns_ >= 5'000'000'000LL;
}

bool FrontierExplorerCore::endpoint_wait_idle() const
{
  return requires_known_endpoint() && frontier_terminal_verified_ && !shutdown_requested &&
         !completion_return_locked_ && !return_to_start_started && !return_to_start_completed &&
         ready_for_shutdown() && goal_state == GoalLifecycleState::IDLE &&
         !ours_endgame_action_uncertain_ && !tag_ch2_waiting_decision_ &&
         !tag_ch2_recovery_waiting_ && pending_frontier_sequence.empty() && !awaiting_map_refresh &&
         map && costmap && start_pose;
}

void FrontierExplorerCore::observe_endpoint_wait(const FrontierSnapshot & snapshot)
{
  auto & w = endpoint_window_;
  if (!w.valid || !endpoint_wait_idle() || !snapshot.all_endpoints_ineligible) {
    w.valid = false;
    return;
  }
  // Static rasters may have constant generations. Count only distinct paired publications.
  const auto stamp = [](const OccupancyGrid2d & grid) {
      const auto & t = grid.map().header.stamp;
      return int64_t(t.sec) * 1'000'000'000LL + t.nanosec;
    };
  const auto raw = stamp(*map);
  const auto global = stamp(*costmap);
  const auto now = callbacks.now_ns();
  const auto wall = callbacks.steady_now_ns();
  if (raw <= 0 || global <= 0 || raw < w.raw || global < w.global ||
    now - std::min(raw, global) > 3'000'000'000LL ||
    std::max(raw, global) - now > 500'000'000LL ||
    (w.raw && wall - w.last_pair > 6'000'000'000LL))
  {
    w.valid = false;
  } else if (raw > w.raw && global > w.global) {
    if (w.raw) {++w.updates;}
    w.raw = raw;
    w.global = global;
    w.last_pair = wall;
  }
}

bool FrontierExplorerCore::check_endpoint_deadline()
{
  if (!exploration_enabled || !all_blocked_since_ns_ ||
    callbacks.steady_now_ns() - *all_blocked_since_ns_ < 20'000'000'000LL)
  {
    return false;
  }
  if (blocked_reason_ == "NO_VERIFIED_ENDPOINT" && endpoint_wait_idle()) {
    const auto pose = callbacks.get_current_pose();
    if (pose) {
      try {
        frontier_snapshot.reset();
        const auto latest = get_frontier_snapshot(
          *pose, frontier_snapshot_min_goal_distance_for_pose(*pose));
        if (!latest.endpoint_input_invalid && (!latest.frontiers.empty() || !latest.endpoint_excluded)) {
          all_blocked_since_ns_.reset();
          return false;
        }
        observe_endpoint_wait(latest);
        const auto & w = endpoint_window_;
        if (w.valid && w.updates >= 2 && blocked_rounds_ >= 3) {
          callbacks.log_info("FRONTIER_COMPLETION reason=ALL_REMAINING_FRONTIERS_INELIGIBLE run_id=" +
            params.tag_ch2_run_id + " session_id=" + params.tag_ch2_candidate_export_session_id +
            " rounds=" + std::to_string(blocked_rounds_) + " pairs=" + std::to_string(w.updates) +
            " excluded=" + std::to_string(latest.endpoint_excluded) +
            " elapsed_ns=" + std::to_string(callbacks.steady_now_ns() - *all_blocked_since_ns_) +
            " raw_ns=" + std::to_string(w.raw) + " global_ns=" + std::to_string(w.global));
          publish_frontier_markers({});
          handle_exploration_complete(*pose);
          return true;
        }
      } catch (const std::out_of_range & exc) {
        callbacks.log_warn(exc.what());
      }
    }
  }
  callbacks.log_warn("ENDPOINT_WAIT_EXHAUSTED rounds=" + std::to_string(blocked_rounds_) +
    " reason=" + blocked_reason_);
  stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:" + blocked_reason_);
  return true;
}

void FrontierExplorerCore::wait_for_verified_endpoint(
  const std::string & reason, const FrontierSnapshot * snapshot)
{
  const auto now = callbacks.steady_now_ns();
  const bool report = endpoint_log_due() || blocked_reason_ != reason;
  if (!all_blocked_since_ns_) {
    all_blocked_since_ns_ = now;
    blocked_rounds_ = 0;
    endpoint_window_ = {};
  }
  if (snapshot) {observe_endpoint_wait(*snapshot);} else {endpoint_window_.valid = false;}
  ++blocked_rounds_;
  blocked_reason_ = reason;
  if (report) {
    blocked_last_log_ns_ = now;
    callbacks.log_warn("ENDPOINT_WAIT reason=" + reason + " rounds=" +
      std::to_string(blocked_rounds_) + " elapsed_ns=" +
      std::to_string(now - *all_blocked_since_ns_) + " map=" +
      std::to_string(map_generation) + " global=" + std::to_string(costmap_generation));
  }
  check_endpoint_deadline();
}

void FrontierExplorerCore::try_send_next_goal()
{
  // Main scheduler entrypoint: exits early unless maps, pose, and lifecycle gates are ready.
  if (!exploration_enabled) {
    return;
  }

  if (completion_return_locked_) {
    poll_completion_return();
    return;
  }
  if (check_endpoint_deadline()) {return;}
  if (return_to_start_completed) {
    // Exploration is fully finished.
    return;
  }

  if (goal_in_progress || cancel_request_in_progress ||
    goal_state != GoalLifecycleState::IDLE || ours_endgame_action_uncertain_ ||
    tag_ch2_waiting_decision_ || tag_ch2_recovery_waiting_ ||
    !map.has_value() || !costmap.has_value()) {
    // Cannot dispatch a new goal while one is active, canceling, uncertain, or before required maps arrive.
    return;
  }

  commit_deferred_costmap_search_input_updates();

  if (awaiting_map_refresh && !post_goal_settle_ready()) {
    // Settle window is still active after previous goal completion.
    return;
  }

  const auto current_pose = callbacks.get_current_pose();
  if (!current_pose.has_value()) {
    // Skip scheduling until TF provides a valid robot pose.
    return;
  }

  if (awaiting_map_refresh) {
    clear_post_goal_wait_state();
  }

  record_start_pose(*current_pose);
  if (ours_satisficing_stop_latched_) {
    if (!cancel_request_in_progress && goal_state == GoalLifecycleState::IDLE &&
      !ours_endgame_action_uncertain_) {
      request_completion_return(*current_pose);
    }
    return;
  }

  if (!pending_frontier_sequence.empty()) {
    // Replacement/preemption path already computed a concrete next target.
    dispatch_pending_frontier_goal(current_pose);
    return;
  }

  FrontierSnapshot snapshot;
  const double min_goal_distance = frontier_snapshot_min_goal_distance_for_pose(*current_pose);
  try {
    snapshot = get_frontier_snapshot(
      *current_pose,
      min_goal_distance);
  } catch (const std::out_of_range & exc) {
    callbacks.log_warn(std::string("Skipping frontier update: ") + exc.what());
    return;
  }

  const auto wait_for_endpoint = [this, &snapshot](const FrontierSnapshot & state) {
      if (!state.endpoint_input_invalid && !state.endpoint_excluded) {return false;}
      wait_for_verified_endpoint(state.endpoint_input_invalid ?
        "ENDPOINT_INPUT_INVALID" : "NO_VERIFIED_ENDPOINT", &state == &snapshot ? &state : nullptr);
      return true;
    };
  if (snapshot.frontiers.empty() && wait_for_endpoint(snapshot)) {return;}
  if (!snapshot.frontiers.empty() && blocked_reason_ == "NO_VERIFIED_ENDPOINT") {
    all_blocked_since_ns_.reset();
  }
  const FrontierSequence & frontiers = snapshot.frontiers;
  SuppressionFilterMetadata normal_suppression_metadata;
  FrontierSequence filtered_frontiers = filter_frontiers_for_suppression(
    frontiers, &normal_suppression_metadata);
  const bool normal_occupied = apply_block_feedback(filtered_frontiers, normal_suppression_metadata);
  const bool normal_blocked = filter_no_progress(filtered_frontiers, normal_suppression_metadata) || normal_occupied;
  if (!exploration_enabled) {return;}
  observe_candidate_batch(
    FrontierDecisionExportEvent::NORMAL_SELECTION,
    snapshot,
    filtered_frontiers,
    *current_pose,
    normal_suppression_metadata);
  bool escape_mode_active = false;
  // Keep the snapshot paired with the candidate sequence selected below.  Escape
  // mode performs a second frontier search at zero distance; passing the normal
  // (possibly empty) snapshot to the policy would silently discard that batch.
  FrontierSnapshot selection_snapshot = snapshot;
  if (filtered_frontiers.empty() && !frontiers.empty()) {
    no_frontiers_reported = false;
    no_reachable_frontier_reported = false;
    publish_frontier_markers(filtered_frontiers);
    if (!all_frontiers_suppressed_reported) {
      callbacks.log_info("All currently detected frontiers are temporarily suppressed");
      all_frontiers_suppressed_reported = true;
    }
    if (!normal_blocked) {handle_all_frontiers_suppressed(*current_pose);}
    return;
  }

  if (filtered_frontiers.empty() && frontiers.empty() && params.escape_enabled && min_goal_distance > 0.0) {
    FrontierSnapshot escape_snapshot;
    try {
      escape_snapshot = get_frontier_snapshot(*current_pose, 0.0);
    } catch (const std::out_of_range & exc) {
      callbacks.log_warn(std::string("Skipping escape-mode frontier update: ") + exc.what());
      return;
    }

    if (escape_snapshot.frontiers.empty() && wait_for_endpoint(escape_snapshot)) {return;}
    SuppressionFilterMetadata escape_suppression_metadata;
    FrontierSequence escape_filtered_frontiers = filter_frontiers_for_suppression(
      escape_snapshot.frontiers, &escape_suppression_metadata);
    const bool escape_occupied = apply_block_feedback(escape_filtered_frontiers, escape_suppression_metadata);
    const bool escape_blocked = filter_no_progress(escape_filtered_frontiers, escape_suppression_metadata) || escape_occupied;
    if (!exploration_enabled) {return;}
    observe_candidate_batch(
      FrontierDecisionExportEvent::ESCAPE_SELECTION,
      escape_snapshot,
      escape_filtered_frontiers,
      *current_pose,
      escape_suppression_metadata);
    if (escape_filtered_frontiers.empty() && !escape_snapshot.frontiers.empty()) {
      no_frontiers_reported = false;
      no_reachable_frontier_reported = false;
      publish_frontier_markers(escape_filtered_frontiers);
      if (!all_frontiers_suppressed_reported) {
        callbacks.log_info("All currently detected frontiers are temporarily suppressed");
        all_frontiers_suppressed_reported = true;
      }
      if (!escape_blocked) {handle_all_frontiers_suppressed(*current_pose);}
      return;
    }

    if (!escape_filtered_frontiers.empty()) {
      filtered_frontiers = std::move(escape_filtered_frontiers);
      selection_snapshot = escape_snapshot;
      escape_mode_active = true;
      callbacks.log_info(
        "No frontier survived the active minimum-distance filters (min_goal_distance=" +
        detail::format_meters(min_goal_distance) +
        "); retrying in escape mode with min-distance search and dispatch bypassed");
    }
  }

  all_frontiers_suppressed_reported = false;
  suppressed_return_to_start_started = false;
  if (filtered_frontiers.empty()) {
    no_reachable_frontier_reported = false;
    publish_frontier_markers(filtered_frontiers);

    if (!no_frontiers_reported) {
      // Log once per no-frontier streak to avoid repetitive output.
      callbacks.log_info("No more frontiers found");
      no_frontiers_reported = true;
    }

    handle_exploration_complete(*current_pose);
    return;
  }

  if (evaluate_ours_endgame(*current_pose, filtered_frontiers)) {return;}
  no_frontiers_reported = false;
  publish_frontier_markers(filtered_frontiers);
  FrontierSequence frontier_sequence;
  std::string selection_mode = "mrtsp";
  if (params.tag_ch2_decision_mode == "tag_ch2_refinement") {
    // TAG_CH2 receives the complete post-suppression pool.  It performs its
    // own top-M, risk and DP ordering; the original MRTSP ordering is not an
    // input identity for the online decision.
    frontier_sequence = filtered_frontiers;
    selection_mode = escape_mode_active ? "tag_ch2_escape_input" : "tag_ch2_input";
  } else {
    // Native MRTSP now enters through the same selection-policy contract used by
    // future Heuristic/Ours implementations. NativeMrtspPolicy delegates to
    // the existing cost/DP implementation, so this migration changes no math.
    if (!params.selection_policy) {
      callbacks.log_error("Selection policy is unavailable; retaining safe idle state");
      return;
    }
    auto selection_snapshot_ptr = std::make_shared<FrontierSnapshot>(selection_snapshot);
    FrontierSelectionContext selection_context;
    selection_context.identity.session_id = "native-mrtsp";
    selection_context.identity.navigation_opportunity_id =
      tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U;
    selection_context.identity.candidate_batch_id = candidate_export_next_batch_id;
    selection_context.identity.decision_attempt_id = selection_request_sequence_ + 1U;
    selection_context.identity.snapshot_generation = static_cast<std::uint64_t>(std::max({
        1,
        snapshot.map_generation,
        snapshot.decision_map_generation,
        snapshot.costmap_generation,
        snapshot.local_costmap_generation}));
    selection_context.identity.request_id = ++selection_request_sequence_;
    active_selection_request_id_ = selection_context.identity.request_id;
    selection_context.robot_pose = *current_pose;
    selection_context.frontier_snapshot = std::move(selection_snapshot_ptr);
    selection_context.trigger = escape_mode_active ?
      SelectionTrigger::ESCAPE_SELECTION : SelectionTrigger::INITIAL_SELECTION;
    selection_context.parameter_identity = params.mrtsp_solver + ":" +
      std::to_string(params.dp_solver_candidate_limit) + ":" +
      std::to_string(params.dp_planning_horizon);
    params.selection_policy->request_selection(
      std::move(selection_context),
      [this, current_pose = *current_pose, escape_mode_active](PolicySelectionResult result) {
        if (!result.identity.valid() || result.identity.request_id != active_selection_request_id_) {
          callbacks.log_debug("Ignoring stale frontier selection policy result");
          return;
        }
        active_selection_request_id_ = 0U;
        if (!result.accepted || result.ordered_frontiers.empty()) {
          if (!no_reachable_frontier_reported) {
            callbacks.log_info(
              "No reachable frontier candidate is available right now; waiting for a map update");
            no_reachable_frontier_reported = true;
          }
          return;
        }
        no_reachable_frontier_reported = false;
        const std::string mode = escape_mode_active ? "escape" : "mrtsp";
        send_frontier_goal(
          result.ordered_frontiers,
          current_pose,
          "Sending frontier goal (" + mode + "): " +
          describe_frontier(result.ordered_frontiers.front()),
          escape_mode_active);
      });
    return;
  }
  if (frontier_sequence.empty()) {
    return;
  }

  if (params.tag_ch2_decision_mode == "tag_ch2_refinement" && callbacks.request_tag_ch2_decision) {
    if (!tag_ch2_navigation_opportunity_active_) {
      tag_ch2_navigation_opportunity_active_ = true;
      ++tag_ch2_navigation_opportunity_id_;
      tag_ch2_decision_attempt_count_ = 0U;
    }
    const bool baseline_fallback = !is_full_plancost_strategy() &&
      params.tag_ch2_baseline_fallback_enabled && tag_ch2_baseline_fallback_pending_;
    std::string recovery_limit_reason;
    const bool input_refresh_exhausted =
      tag_ch2_input_refresh_failure_count_ > 0U &&
      tag_ch2_input_refresh_budget_exhausted(&recovery_limit_reason);
    const bool nonrefresh_exhausted = tag_ch2_nonrefresh_failure_count_ >= 2U;
    // Decision attempts are an audit identity, not a recovery-failure budget.
    // Normal preemption may create many valid decisions in one opportunity;
    // only consecutive inability to recover a valid result is bounded here.
    if (input_refresh_exhausted || nonrefresh_exhausted) {
      callbacks.log_warn(
        "TAG_CH2 navigation opportunity " + std::to_string(tag_ch2_navigation_opportunity_id_) +
        " exhausted bounded recovery decision attempts (EXPLORATION_RECOVERY_EXHAUSTED:" +
        (input_refresh_exhausted ? recovery_limit_reason : "NONREFRESH_FAILURE_LIMIT") + ")");
      stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:" +
        (input_refresh_exhausted ? recovery_limit_reason : "NONREFRESH_FAILURE_LIMIT"));
      return;
    }
    const auto decision_id = ++tag_ch2_decision_sequence_;
    if (params.tag_ch2_selection_policy) {
      FrontierSelectionContext selection_context;
      selection_context.identity.session_id = params.tag_ch2_candidate_export_session_id;
      selection_context.identity.navigation_opportunity_id = tag_ch2_navigation_opportunity_id_;
      selection_context.identity.candidate_batch_id =
        tag_ch2_last_exported_batch_id_ != 0U ?
        tag_ch2_last_exported_batch_id_ : candidate_export_next_batch_id;
      selection_context.identity.decision_attempt_id = tag_ch2_decision_attempt_count_ + 1U;
      selection_context.identity.snapshot_generation = static_cast<std::uint64_t>(std::max({
          1, selection_snapshot.map_generation, selection_snapshot.decision_map_generation,
          selection_snapshot.costmap_generation, selection_snapshot.local_costmap_generation}));
      selection_context.identity.request_id = decision_id;
      selection_context.robot_pose = *current_pose;
      auto policy_snapshot = std::make_shared<FrontierSnapshot>(selection_snapshot);
      policy_snapshot->frontiers = frontier_sequence;
      policy_snapshot->signature = frontier_signature(frontier_sequence);
      selection_context.frontier_snapshot = std::move(policy_snapshot);
      selection_context.trigger = escape_mode_active ?
        SelectionTrigger::ESCAPE_SELECTION : SelectionTrigger::INITIAL_SELECTION;
      selection_context.parameter_identity = "tag_ch2_refinement";
      requested_map_generation_ = map_generation;
      requested_cost_receives_ = cost_receives_;
      tag_ch2_waiting_decision_ = true;
      tag_ch2_active_decision_id_ = decision_id;
      tag_ch2_pending_frontier_sequence_ = frontier_sequence;
      tag_ch2_pending_robot_pose_ = *current_pose;
      params.tag_ch2_selection_policy->request_selection(
        std::move(selection_context),
        [this](PolicySelectionResult result) {
          if (!result.accepted || !result.selected_source_index.has_value()) {
            cancel_tag_ch2_decision(result.reason.empty() ? "SELECTION_REJECTED" : result.reason);
            return;
          }
          geometry_msgs::msg::PoseStamped selected_goal;
          if (result.selected_goal.has_value()) {
            selected_goal = *result.selected_goal;
          }
          accept_tag_ch2_decision(
            result.identity.request_id,
            result.selected_sequence_index.value_or(*result.selected_source_index),
            selected_goal,
            result.status,
            result.reason,
            result.identity.session_id,
            result.identity.candidate_batch_id,
            *result.selected_source_index);
        });
      ++tag_ch2_decision_attempt_count_;
      if (baseline_fallback) {
        tag_ch2_baseline_fallback_pending_ = false;
        tag_ch2_baseline_fallback_used_ = true;
      }
      requested_map_generation_ = map_generation;
      requested_cost_receives_ = cost_receives_;
      tag_ch2_waiting_decision_ = true;
      tag_ch2_active_decision_id_ = decision_id;
      tag_ch2_pending_frontier_sequence_ = frontier_sequence;
      tag_ch2_pending_robot_pose_ = *current_pose;
      callbacks.log_info("TAG_CH2 decision requested; original MRTSP dispatch is suspended");
      return;
    }
    callbacks.log_warn("TAG_CH2 decision request was not accepted; retaining safe idle state");
    return;
  }

  send_frontier_goal(
    frontier_sequence,
    *current_pose, "Sending frontier goal (" + selection_mode + "): " +
    describe_frontier(frontier_sequence.front()),
    escape_mode_active);
}

bool FrontierExplorerCore::accept_tag_ch2_decision(
  std::uint64_t decision_id, std::uint32_t sequence_index,
  const geometry_msgs::msg::PoseStamped & goal_pose,
  const std::string & status, const std::string & reason,
  const std::string & session_id, std::uint64_t batch_id,
  std::uint32_t selected_source_index)
{
  const bool baseline_result = status == "FALLBACK_SELECTED";
  if (is_full_plancost_strategy() && baseline_result) {
    callbacks.log_error("Rejected FALLBACK_SELECTED under FULL_PLANCOST_* strategy");
    stop_exploration_session("SAFETY_BLOCKED_BASELINE_FALLBACK_FORBIDDEN_IN_FULL_PLANCOST");
    return false;
  }
  if (baseline_result &&
    (!std::isfinite(goal_pose.pose.position.x) || !std::isfinite(goal_pose.pose.position.y) ||
    goal_pose.header.frame_id.empty() || !map.has_value() || !costmap.has_value())) {
    callbacks.log_warn("Rejected TAG_CH2 goal: current goal/map/costmap validity gate failed");
    cancel_tag_ch2_decision("BASELINE_GOAL_VALIDITY_FAILED");
    return false;
  }
  if (baseline_result) {
    const std::pair<double, double> goal{goal_pose.pose.position.x, goal_pose.pose.position.y};
    const auto global_cost = world_point_cost(costmap, goal);
    const auto local_failure = endpoint_cost_status(goal, "fallback", decision_id, batch_id);
    if (!global_cost.has_value() ||
      local_failure ||
      *global_cost >= params.occ_threshold)
    {
      callbacks.log_warn("Rejected TAG_CH2 fallback goal: current goal is outside or blocked");
      cancel_tag_ch2_decision("BASELINE_GOAL_BLOCKED");
      return false;
    }
  }
  if (!tag_ch2_waiting_decision_ || tag_ch2_recovery_waiting_ || decision_id == 0U ||
    decision_id != tag_ch2_active_decision_id_ || !exploration_enabled || goal_in_progress ||
    cancel_request_in_progress || goal_state != GoalLifecycleState::IDLE ||
    sequence_index >= tag_ch2_pending_frontier_sequence_.size() ||
    (status != "ONLINE_SELECTED" && status != "FALLBACK_SELECTED"))
  {
    callbacks.log_warn("Rejected TAG_CH2 decision result: identity, lifecycle, or status invalid");
    return false;
  }
  const auto frontier = tag_ch2_pending_frontier_sequence_[sequence_index];
  auto current_pose = callbacks.get_current_pose();
  if (!current_pose.has_value()) {
    current_pose = tag_ch2_pending_robot_pose_;
  }
  if (!current_pose.has_value() || !map.has_value() || !costmap.has_value()) {
    callbacks.log_warn("Rejected TAG_CH2 goal: live Explorer pose/map/costmap unavailable");
    cancel_tag_ch2_decision("LIVE_DISPATCH_CONTEXT_UNAVAILABLE");
    return false;
  }
  bool occupied = false;
  if (const auto cost_status = endpoint_cost_status(
      frontier_position(frontier), "selected", decision_id, batch_id, &occupied);
    cost_status.has_value())
  {
    if (occupied && is_full_plancost_strategy()) {
      const auto point = frontier_position(frontier);
      blocked_endpoints_[point] = point;
    }
    callbacks.log_warn("Rejected TAG_CH2 frontier before unified dispatch: " + *cost_status);
    if (is_full_plancost_strategy() &&
      (*cost_status == "GLOBAL_COST_UNVERIFIED" || *cost_status == "RAW_ENDPOINT_NOT_FREE"))
    {
      frontier_snapshot.reset();
      cancel_tag_ch2_decision("TAG_CH2_" + *cost_status);
    } else {
      cancel_tag_ch2_decision("TAG_CH2_SELECTED_FRONTIER_BLOCKED");
    }
    return false;
  }
  pending_tag_ch2_dispatch_context_ = TagCh2DispatchContext{
    session_id,
    batch_id,
    decision_id,
    tag_ch2_navigation_opportunity_id_,
    tag_ch2_decision_attempt_count_,
    sequence_index,
    selected_source_index};
  tag_ch2_waiting_decision_ = false;
  set_tag_ch2_recovery_waiting(false);
  tag_ch2_preemption_pending_ = false;
  tag_ch2_active_decision_id_ = 0U;
  tag_ch2_pending_frontier_sequence_.clear();
  active_selection_request_id_ = 0U;
  tag_ch2_pending_robot_pose_.reset();
  const bool dispatched = send_selected_frontier_goal(frontier, *current_pose, status, reason);
  if (dispatched) {
    // A trusted dispatch starts a fresh recovery window.  The lifetime query
    // budget remains owned by the online decision node and is never reset here.
    tag_ch2_input_refresh_failure_count_ = 0U;
    tag_ch2_nonrefresh_failure_count_ = 0U;
    tag_ch2_input_refresh_started_steady_ns_.reset();
  }
  return dispatched;
}

bool FrontierExplorerCore::send_selected_frontier_goal(
  const FrontierLike & frontier,
  const geometry_msgs::msg::Pose & current_pose,
  const std::string & status,
  const std::string & reason)
{
  // A FULL matrix prices the exact exported endpoint. Recheck it without moving it.
  const auto goal_pose = build_dispatch_goal_pose(
    frontier, current_pose, is_full_plancost_strategy());
  if (debug_outputs_enabled()) {
    callbacks.publish_selected_frontier_pose(goal_pose);
  }
  return send_pose_goal(
    goal_pose, "tag_ch2_refinement", frontier, {frontier},
    "Sending TAG_CH2 unified frontier goal (" + status + "): " + reason);
}

void FrontierExplorerCore::handle_tag_ch2_decision_result(
  const msg::TagCh2DecisionResult & message,
  const std::optional<msg::TagCh2FrontierBatch> & active_batch,
  const std::vector<std::uint32_t> & expected_source_indices,
  bool legacy_decision_path_enabled)
{
  const bool full_plancost = is_full_plancost_strategy();
  if (!exploration_enabled || !tag_ch2_waiting_decision_ || !active_batch ||
    message.decision_id == 0U || message.session_id != active_batch->session_id ||
    message.batch_id != active_batch->batch_id ||
    message.decision_id != tag_ch2_active_decision_id_)
  {
    if (callbacks.log_warn) {
      callbacks.log_warn("Ignoring TAG_CH2 result with stale or inactive request identity");
    }
    return;
  }
  if (!message.query_cleanup_confirmed) {
    if (callbacks.log_error) {
      callbacks.log_error(
        "TAG_CH2 result for current request has unconfirmed query cleanup; entering SAFETY_BLOCKED");
    }
    stop_exploration_session("SAFETY_BLOCKED_QUERY_CLEANUP_UNCONFIRMED");
    return;
  }
  if (message.lightweight_noncertified_estimate && callbacks.log_info) {
    callbacks.log_info(
      "LIGHTWEIGHT_NONCERTIFIED_ESTIMATE decision=" + std::to_string(message.decision_id) +
      " matrix=" + std::to_string(message.matrix_revision) + " cleanup=confirmed");
  }

  const auto enter_recovery_wait = [this, &message](const std::string & cancel_detail) {
      callbacks.log_info("CH2_TIMING phase=recovery_begin session=" + message.session_id +
        " decision=" + std::to_string(message.decision_id) +
        " ns=" + std::to_string(callbacks.steady_now_ns()));
      tag_ch2_recovery_waiting_ = true;
      if (callbacks.publish_tag_ch2_decision_cancel) {
        callbacks.publish_tag_ch2_decision_cancel(
          msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, cancel_detail);
      }
      cancel_tag_ch2_decision(cancel_detail);
      frontier_snapshot.reset();
      if (callbacks.invalidate_tag_ch2_exported_batch) {
        callbacks.invalidate_tag_ch2_exported_batch();
      }
      if (callbacks.schedule_tag_ch2_recovery_timer) {
        callbacks.schedule_tag_ch2_recovery_timer(std::chrono::milliseconds(200));
      }
    };

  if (full_plancost) {
    if (message.baseline_fallback ||
      message.status == msg::TagCh2DecisionResult::STATUS_FALLBACK_SELECTED)
    {
      record_tag_ch2_nonrefresh_failure();
      if (callbacks.log_error) {
        callbacks.log_error("FULL_PLANCOST forbids baseline fallback; stopping exploration session");
      }
      stop_exploration_session("SAFETY_BLOCKED_BASELINE_FALLBACK_FORBIDDEN_IN_FULL_PLANCOST");
      return;
    }

    switch (message.full_plancost_status) {
      case msg::TagCh2DecisionResult::FULL_STATUS_SAFETY_BLOCKED:
        if (callbacks.log_error) {
          callbacks.log_error(
            "FULL_PLANCOST typed SAFETY_BLOCKED; stopping without recovery-text reinterpretation");
        }
        stop_exploration_session("SAFETY_BLOCKED");
        return;

      case msg::TagCh2DecisionResult::FULL_STATUS_RESOURCE_EXHAUSTED:
        if (callbacks.log_warn) {
          callbacks.log_warn("FULL_PLANCOST typed RESOURCE_EXHAUSTED; stopping exploration session");
        }
        stop_exploration_session("PLANNER_RESOURCE_EXHAUSTED");
        return;

      case msg::TagCh2DecisionResult::FULL_STATUS_MAP_REBUILD_REQUIRED:
      {
        record_tag_ch2_input_refresh_failure();
        std::string limit_reason;
        if (tag_ch2_input_refresh_budget_exhausted(&limit_reason)) {
          if (callbacks.publish_tag_ch2_decision_cancel) {
            callbacks.publish_tag_ch2_decision_cancel(
              msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, message.reason);
          }
          cancel_tag_ch2_decision(message.reason);
          stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:" + limit_reason);
          return;
        }
        enter_recovery_wait("MAP_REBUILD_REQUIRED: " + message.reason);
        geometry_wake_pending_ = true;
        wake_geometry_if_ready();
        return;
      }

      case msg::TagCh2DecisionResult::FULL_STATUS_PLANNER_TEMPORARY_FAILURE:
      case msg::TagCh2DecisionResult::FULL_STATUS_PARTIAL_MATRIX_UNUSABLE:
      case msg::TagCh2DecisionResult::FULL_STATUS_NO_SAFE_TARGET:
        record_tag_ch2_nonrefresh_failure();
        if (tag_ch2_nonrefresh_failure_count_ >= 2U) {
          if (callbacks.publish_tag_ch2_decision_cancel) {
            callbacks.publish_tag_ch2_decision_cancel(
              msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, message.reason);
          }
          cancel_tag_ch2_decision(message.reason);
          stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:NONREFRESH_FAILURE_LIMIT");
          return;
        }
        enter_recovery_wait("FULL_PLANCOST_RECOVERABLE_FAILURE: " + message.reason);
        return;

      case msg::TagCh2DecisionResult::FULL_STATUS_DECISION_SELECTED:
        if (message.status != msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED) {
          record_tag_ch2_nonrefresh_failure();
          if (callbacks.publish_tag_ch2_decision_cancel) {
            callbacks.publish_tag_ch2_decision_cancel(
              msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, "STATUS_MISMATCH_WITH_DECISION_SELECTED");
          }
          cancel_tag_ch2_decision("STATUS_MISMATCH_WITH_DECISION_SELECTED");
          return;
        }
        break;

      case msg::TagCh2DecisionResult::FULL_STATUS_UNSPECIFIED:
      default:
        record_tag_ch2_nonrefresh_failure();
        if (callbacks.publish_tag_ch2_decision_cancel) {
          callbacks.publish_tag_ch2_decision_cancel(
            msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, "UNSPECIFIED_FULL_PLANCOST_STATUS");
        }
        cancel_tag_ch2_decision("UNSPECIFIED_FULL_PLANCOST_STATUS");
        return;
    }
  } else if (message.status != msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED &&
    message.status != msg::TagCh2DecisionResult::STATUS_FALLBACK_SELECTED)
  {
    if (message.baseline_fallback) {
      record_tag_ch2_nonrefresh_failure();
      cancel_tag_ch2_decision("BASELINE_FALLBACK_FAILED");
      stop_exploration_session("BASELINE_FALLBACK_FAILED");
      return;
    }
    const bool input_refresh =
      message.decision_reason_code == msg::TagCh2DecisionResult::REASON_CURRENCY_INPUT_REFRESH ||
      (message.recoverable_raw_cost_change &&
      message.status == msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED);
    if (!input_refresh) {
      record_tag_ch2_nonrefresh_failure();
      if (callbacks.publish_tag_ch2_decision_cancel) {
        callbacks.publish_tag_ch2_decision_cancel(
          msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, message.reason);
      }
      cancel_tag_ch2_decision(message.reason);
      return;
    }
    record_tag_ch2_input_refresh_failure();
    std::string limit_reason;
    if (tag_ch2_input_refresh_budget_exhausted(&limit_reason)) {
      if (callbacks.publish_tag_ch2_decision_cancel) {
        callbacks.publish_tag_ch2_decision_cancel(
          msg::TagCh2DecisionCancel::REASON_REQUEST_INVALID, message.reason);
      }
      cancel_tag_ch2_decision(message.reason);
      stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:" + limit_reason);
      return;
    }
    enter_recovery_wait("RECOVERABLE_DECISION_FAILURE: " + message.reason);
    return;
  }

  if (message.selected_sequence_index >= expected_source_indices.size() ||
    expected_source_indices.empty() ||
    expected_source_indices[message.selected_sequence_index] != message.selected_source_index ||
    message.selected_sequence_index >= tag_ch2_pending_frontier_sequence_.size())
  {
    if (callbacks.log_warn) {
      callbacks.log_warn("Rejecting TAG_CH2 result with source/sequence mapping mismatch");
    }
    record_tag_ch2_nonrefresh_failure();
    cancel_tag_ch2_decision("SOURCE_SEQUENCE_MAPPING_MISMATCH");
    return;
  }
  const auto match = std::find_if(
    active_batch->candidates.begin(), active_batch->candidates.end(),
    [&message](const auto & candidate) {
      return candidate.source_index == message.selected_source_index;
    });
  const auto & pending_frontier = tag_ch2_pending_frontier_sequence_[message.selected_sequence_index];
  const bool same_cell = match != active_batch->candidates.end() &&
    match->center_cell_x == pending_frontier.center_cell.first &&
    match->center_cell_y == pending_frontier.center_cell.second;
  const bool same_pending_goal = match != active_batch->candidates.end() &&
    (!pending_frontier.goal_point ||
    (match->has_goal_point &&
    std::abs(match->goal_point.x - pending_frontier.goal_point->first) < 1.0e-6 &&
    std::abs(match->goal_point.y - pending_frontier.goal_point->second) < 1.0e-6));
  if (match == active_batch->candidates.end() || !match->has_goal_point ||
    !same_cell || !same_pending_goal ||
    match->goal_point.x != message.selected_goal.pose.position.x ||
    match->goal_point.y != message.selected_goal.pose.position.y ||
    message.selected_goal.header.frame_id.empty() ||
    message.selected_goal.header.frame_id != active_batch->header.frame_id ||
    !message.query_cleanup_confirmed)
  {
    if (callbacks.log_warn) {
      callbacks.log_warn("Rejecting TAG_CH2 result with invalid frozen endpoint, pool, or cleanup state");
    }
    record_tag_ch2_nonrefresh_failure();
    cancel_tag_ch2_decision("RESULT_ENDPOINT_OR_CLEANUP_MISMATCH");
    return;
  }

  const std::string status = message.status == msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED ?
    "ONLINE_SELECTED" : "FALLBACK_SELECTED";
  if (params.tag_ch2_selection_policy &&
    params.tag_ch2_selection_policy->complete_selection(
      message.decision_id, message.selected_source_index, status, message.reason,
      message.selected_goal, message.selected_sequence_index))
  {
    return;
  }
  if (params.tag_ch2_decision_mode == "tag_ch2_refinement" && !legacy_decision_path_enabled) {
    if (callbacks.log_warn) {
      callbacks.log_warn("Rejecting TAG_CH2 result: policy completion was not accepted");
    }
    record_tag_ch2_nonrefresh_failure();
    cancel_tag_ch2_decision("POLICY_COMPLETION_NOT_ACCEPTED");
    return;
  }
  if (!accept_tag_ch2_decision(
      message.decision_id, message.selected_sequence_index, message.selected_goal,
      status, message.reason, message.session_id, message.batch_id,
      message.selected_source_index))
  {
    if (callbacks.log_warn) {
      callbacks.log_warn("TAG_CH2 result rejected by core lifecycle gate");
    }
  }
}

void FrontierExplorerCore::cancel_tag_ch2_decision(const std::string & reason)
{
  const auto cancelled_id = tag_ch2_active_decision_id_;
  if (!tag_ch2_waiting_decision_ && cancelled_id == 0U) {return;}
  tag_ch2_waiting_decision_ = false;
  tag_ch2_active_decision_id_ = 0U;
  tag_ch2_pending_frontier_sequence_.clear();
  tag_ch2_pending_robot_pose_.reset();
  if (params.tag_ch2_selection_policy && cancelled_id != 0U) {
    SelectionIdentity cancel_id;
    cancel_id.request_id = cancelled_id;
    params.tag_ch2_selection_policy->cancel_selection(cancel_id);
  }
  // Cancellation is not a new navigation opportunity; retain the local
  // attempt count across changing decision/batch identities.
  callbacks.log_warn("TAG_CH2 decision cancelled: " + reason);
}

bool FrontierExplorerCore::filter_no_progress(
  FrontierSequence & sequence, SuppressionFilterMetadata & metadata)
{
  if (!is_full_plancost_strategy()) {return false;}
  const auto now = callbacks.now_ns();
  const auto before = sequence.size();
  for (std::size_t i = before; i-- > 0;) {
    if (no_progress_memory_.contains(frontier_position(sequence[i]), now)) {
      metadata.runtime_active = true;
      metadata.retained_source_indices.erase(metadata.retained_source_indices.begin() + i);
      sequence.erase(sequence.begin() + i);
    }
  }
  // A nonempty input emptied here must wait, never signal frontier exhaustion.
  return before != sequence.size();
}

bool FrontierExplorerCore::apply_block_feedback(
  FrontierSequence & sequence, SuppressionFilterMetadata & metadata)
{
  if (blocked_endpoints_.empty() || !is_full_plancost_strategy()) {return false;}
  // Keys are original map goals. Values are the actual vetoed endpoints after adjustment.
  bool removed = false;
  for (std::size_t i = sequence.size(); i-- > 0;) {
    const auto point = frontier_position(sequence[i]);
    if (!std::isfinite(point.first) || !std::isfinite(point.second)) {continue;}
    const auto it = blocked_endpoints_.find(point);
    if (it == blocked_endpoints_.end()) {continue;}
    if (local_costmap && !endpoint_cost_status(it->second, "feedback")) {
      callbacks.log_info("TAG_CH2_BLOCK_RELEASE");
      blocked_endpoints_.erase(it);
      continue;
    }
    metadata.runtime_active = true;
    metadata.retained_source_indices.erase(metadata.retained_source_indices.begin() + i);
    sequence.erase(sequence.begin() + i);
    removed = true;
  }
  // Count continuous starvation in steady time, not the number of map callbacks.
  if (sequence.empty() && removed) {
    wait_for_verified_endpoint("ALL_ENDPOINTS_BLOCKED");
  }
  return removed;
}

void FrontierExplorerCore::reset_exploration_runtime_state(bool clear_maps)
{
  frontier_terminal_verified_ = false;
  blocked_endpoints_.clear();
  no_progress_memory_.clear();
  no_progress_cancel_id_.reset();
  all_blocked_since_ns_.reset();
  clear_post_goal_wait_state();
  clear_active_goal_progress_state();

  no_frontiers_reported = false;
  no_reachable_frontier_reported = false;
  all_frontiers_suppressed_reported = false;
  completion_return_locked_ = false;
  completion_return_retries_ = 0;
  completion_retry_at_ns_.reset();
  return_to_start_started = false;
  return_to_start_completed = false;
  suppressed_return_to_start_started = false;
  cancel_request_in_progress = false;
  pending_cancel_reason.reset();
  pending_frontier_sequence.clear();
  tag_ch2_waiting_decision_ = false;
  set_tag_ch2_recovery_waiting(false);
  tag_ch2_preemption_pending_ = false;
  const auto cancelled_id = tag_ch2_active_decision_id_;
  tag_ch2_last_exported_batch_id_ = 0U;
  tag_ch2_active_decision_id_ = 0U;
  tag_ch2_pending_frontier_sequence_.clear();
  tag_ch2_pending_robot_pose_.reset();
  if (params.tag_ch2_selection_policy && cancelled_id != 0U) {
    SelectionIdentity cancel_id;
    cancel_id.request_id = cancelled_id;
    params.tag_ch2_selection_policy->cancel_selection(cancel_id);
  }
  tag_ch2_decision_attempt_count_ = 0U;
  tag_ch2_input_refresh_failure_count_ = 0U;
  tag_ch2_nonrefresh_failure_count_ = 0U;
  tag_ch2_input_refresh_started_steady_ns_.reset();
  tag_ch2_baseline_fallback_pending_ = false;
  tag_ch2_baseline_fallback_used_ = false;
  tag_ch2_navigation_opportunity_active_ = false;
  pending_tag_ch2_dispatch_context_.reset();
  pending_frontier_selection_mode.clear();
  pending_frontier_dispatch_context.clear();
  active_goal_blocked_reason.reset();
  pending_costmap_search_input_update = false;
  pending_local_costmap_search_input_update = false;
  distance_completed_frontier.reset();
  first_unstable_seen_ = false;
  zero_probe_.reset();
  last_low_gain_reselection_time_ns.reset();
  reset_replacement_candidate_tracking();
  last_published_frontier_signature.reset();
  frontier_snapshot.reset();
  raw_frontier_debug_cache.reset();
  mrtsp_order_cache.reset();
  frontier_suppression_.reset();
  frontier_suppression_activation_ns_.reset();

  if (clear_maps) {
    map.reset();
    endpoint_raw_map_.reset();
    endpoint_raw_generation_ = -1;
    decision_map.reset();
    decision_map_msg.reset();
    decision_map_workspace = DecisionMapWorkspace{};
    costmap.reset();
    local_costmap.reset();
    map_generation = 0;
    decision_map_generation = 0;
    costmap_generation = 0;
    local_costmap_generation = 0;
    decision_map_dirty = false;
    decision_map_cache_hits = 0;
    decision_map_cache_misses = 0;
    frontier_snapshot_cache_hits = 0;
    frontier_snapshot_cache_misses = 0;
    mrtsp_order_cache_hits = 0;
    mrtsp_order_cache_misses = 0;
  }
}

void FrontierExplorerCore::start_exploration_session()
{
  reset_exploration_runtime_state(true);
  endgame_progress_.clear(); endgame_previous_map_.reset(); endgame_previous_pose_.reset();
  endgame_motion_ = 0.0; endgame_new_known_ = 0.0;
  ours_satisficing_stop_latched_ = false;
  ours_endgame_action_uncertain_ = false;
  exploration_enabled = true;
  if (params.frontier_suppression_enabled) {
    frontier_suppression_activation_ns_ =
      callbacks.now_ns() +
      static_cast<int64_t>(params.frontier_suppression_startup_grace_period_s * 1e9);
  }
}

void FrontierExplorerCore::stop_exploration_session(const std::string & reason)
{
  // Emit the diagnostic event before reset_exploration_runtime_state() clears
  // the identity and bounded-recovery counters.  This is observation only:
  // failure to parse or persist a log line must never change stop semantics.
  const auto run_id = params.tag_ch2_run_id.empty() ?
    std::string("NOT_AVAILABLE") : params.tag_ch2_run_id;
  const auto session_id = params.tag_ch2_candidate_export_enabled ?
    (params.tag_ch2_candidate_export_session_id.empty() ?
    std::string("NOT_AVAILABLE") : params.tag_ch2_candidate_export_session_id) :
    std::string("NOT_APPLICABLE");
  callbacks.log_warn(
    "EXPLORATION_SESSION_STOP_REQUESTED event_name=EXPLORATION_SESSION_STOP_REQUESTED "
    "reason=\"" + quoted_event_value(reason) + "\" "
    "reason_category=" + stop_reason_category(reason) +
    " run_id=\"" + quoted_event_value(run_id) + "\" " +
    " session_id=\"" + quoted_event_value(session_id) + "\" "
    "monotonic_timestamp_ns=" + std::to_string(callbacks.steady_now_ns()) +
    " source_component=frontier_explorer_core "
    "source_function=FrontierExplorerCore::stop_exploration_session "
    "navigation_opportunity_id=" + std::to_string(tag_ch2_navigation_opportunity_id_) +
    " decision_id=" + std::to_string(tag_ch2_active_decision_id_) +
    " candidate_batch_id=" + std::to_string(
      pending_tag_ch2_dispatch_context_ ? pending_tag_ch2_dispatch_context_->batch_id : 0U) +
    " input_refresh_failure_count=" + std::to_string(tag_ch2_input_refresh_failure_count_) +
    " nonrefresh_failure_count=" + std::to_string(tag_ch2_nonrefresh_failure_count_) +
    " goal_in_progress=" + std::string(goal_in_progress ? "true" : "false") +
    " cancel_request_in_progress=" +
    std::string(cancel_request_in_progress ? "true" : "false"));
  if (callbacks.cancel_tag_ch2_recovery_timer) {
    callbacks.cancel_tag_ch2_recovery_timer();
  }
  if (callbacks.publish_tag_ch2_decision_cancel && tag_ch2_waiting_decision_) {
    callbacks.publish_tag_ch2_decision_cancel(msg::TagCh2DecisionCancel::REASON_STOP, reason);
  }
  exploration_enabled = false;
  reset_exploration_runtime_state(true);
  if (goal_in_progress) {
    request_active_goal_cancel(reason);
  }
}

bool FrontierExplorerCore::ready_for_shutdown() const
{
  return !goal_in_progress && !cancel_request_in_progress;
}

void FrontierExplorerCore::set_goal_state(GoalLifecycleState state)
{
  // Keep enum state and convenience bool in sync from one write location.
  goal_state = state;
  // IDLE <-> non-IDLE mapping kept centralized to avoid inconsistent flags.
  goal_in_progress = state != GoalLifecycleState::IDLE;
}

void FrontierExplorerCore::mark_dispatch_state(int dispatch_id, GoalLifecycleState state)
{
  // Tracks lifecycle by dispatch id for stale callback filtering and diagnostics.
  dispatch_states[dispatch_id] = state;
}

void FrontierExplorerCore::reset_replacement_candidate_tracking()
{
  // Clear both candidate payload and debounce counter together to avoid stale "stable" hits.
  replacement_candidate_frontier.reset();
  replacement_candidate_hits = 0;
}

bool FrontierExplorerCore::has_stable_replacement_candidate(const FrontierSequence & frontier_sequence)
{
  if (frontier_sequence.empty()) {
    reset_replacement_candidate_tracking();
    return false;
  }

  const FrontierLike & selected_frontier = frontier_sequence.front();
  if (replacement_candidate_frontier.has_value() &&
    are_frontiers_equivalent(selected_frontier, replacement_candidate_frontier))
  {
    // Debounce only the selected replacement frontier. Later MRTSP order entries may change
    // without changing the actual replacement target, and Python reference behavior treats
    // that case as stable.
    replacement_candidate_hits += 1;
  } else {
    // New candidate observed; restart stability counter.
    replacement_candidate_frontier = selected_frontier;
    replacement_candidate_hits = 1;
  }

  // Candidate is considered stable only after configurable repeated hits.
  return replacement_candidate_hits >= replacement_required_hits;
}

std::optional<std::pair<double, double>> FrontierExplorerCore::active_goal_target_point() const
{
  if (active_goal_pose.has_value()) {
    return std::pair<double, double>{
      active_goal_pose->pose.position.x,
      active_goal_pose->pose.position.y,
    };
  }

  if (active_goal_frontier.has_value()) {
    return frontier_position(*active_goal_frontier);
  }

  return std::nullopt;
}

FrontierLike FrontierExplorerCore::frontier_with_goal_point(
  const FrontierLike & frontier,
  const std::pair<double, double> & goal_point) const
{
  FrontierLike updated_frontier = frontier;
  updated_frontier.goal_point = goal_point;
  return updated_frontier;
}

std::optional<double> FrontierExplorerCore::active_goal_visible_reveal_length() const
{
  if (!map.has_value() || !costmap.has_value() || !active_goal_frontier.has_value()) {
    return std::nullopt;
  }

  // Model the sensor at the dispatched target pose, not at the robot's current pose.
  // This keeps the gain estimate aligned with "what would be revealed if we finish this goal?"
  const auto goal_point = active_goal_target_point();
  if (!goal_point.has_value()) {
    return std::nullopt;
  }
  const auto reference_point = frontier_reference_point(*active_goal_frontier);
  double heading = 0.0;
  const double dx = reference_point.first - goal_point->first;
  const double dy = reference_point.second - goal_point->second;
  if (std::hypot(dx, dy) > 1e-6) {
    // Preferred heading points from the dispatched goal toward the frontier reference geometry.
    heading = std::atan2(dy, dx);
  } else if (active_goal_pose.has_value()) {
    // Degenerate frontier geometry falls back to the yaw of the already-dispatched goal pose.
    heading = detail::yaw_from_quaternion(active_goal_pose->pose.orientation);
  }

  const double yaw_offset_rad = params.goal_preemption_lidar_yaw_offset_deg * (detail::kPi / 180.0);
  geometry_msgs::msg::Pose sensor_pose;
  sensor_pose.position.x = goal_point->first;
  sensor_pose.position.y = goal_point->second;
  sensor_pose.orientation = detail::quaternion_from_yaw(heading + yaw_offset_rad);

  // The helper returns a local, occlusion-aware reveal length estimate around the target pose.
  const auto visible_reveal_bounds =
    active_goal_frontier->visible_reveal_bounds;

  const auto visible_gain = compute_visible_reveal_gain(
    sensor_pose,
    *map,
    *costmap,
    local_costmap,
    params.goal_preemption_lidar_range_m,
    params.goal_preemption_lidar_fov_deg,
    params.goal_preemption_lidar_ray_step_deg,
    visible_reveal_bounds);
  if (!visible_gain.has_value()) {
    return std::nullopt;
  }

  return visible_gain->visible_reveal_length_m;
}

double FrontierExplorerCore::frontier_snapshot_min_goal_distance_for_pose(
  const geometry_msgs::msg::Pose & current_pose)
{
  if (!distance_completed_frontier.has_value() ||
    params.goal_preemption_complete_if_within_m <= 0.0)
  {
    return params.frontier_candidate_min_goal_distance_m;
  }

  const auto completed_goal = frontier_position(*distance_completed_frontier);
  const double completed_distance = std::hypot(
    completed_goal.first - current_pose.position.x,
    completed_goal.second - current_pose.position.y);
  if (completed_distance > params.goal_preemption_complete_if_within_m) {
    distance_completed_frontier.reset();
    return params.frontier_candidate_min_goal_distance_m;
  }

  return std::max(
    params.frontier_candidate_min_goal_distance_m,
    params.goal_preemption_complete_if_within_m);
}

void FrontierExplorerCore::consider_preempt_active_goal(const std::string & trigger_source)
{
  const auto probe_log = [this](const std::string & event) {
      callbacks.log_info("ZERO_RECHECK dispatch_id=" + std::to_string(current_dispatch_id) +
        " map=" + std::to_string(map_generation) + " ns=" +
        std::to_string(callbacks.now_ns()) + " event=" + event);
    };
  if (zero_probe_ && (!exploration_enabled || !map || !costmap || !goal_handle ||
    !goal_in_progress || !active_goal_frontier || cancel_request_in_progress ||
    tag_ch2_preemption_pending_ || goal_state != GoalLifecycleState::ACTIVE ||
    zero_probe_->dispatch != current_dispatch_id || zero_probe_->handle.lock() != goal_handle))
  {
    zero_probe_.reset();
  }
  if (!exploration_enabled) {
    // A queued map/preemption callback must not revive dispatch after an immediate Stop.
    return;
  }

  // Costmap-triggered calls only update blocked reason; map-triggered calls may reseat goals.
  const bool completion_distance_enabled = params.goal_preemption_complete_if_within_m > 0.0;
  const bool preemption_allowed = (
    params.goal_preemption_enabled ||
    params.goal_skip_on_blocked_goal ||
    completion_distance_enabled);
  if (!preemption_allowed) {
    return;
  }

  if (!map.has_value() || !costmap.has_value() || !goal_in_progress || !active_goal_frontier.has_value()) {
    // Preemption logic requires an active frontier goal plus current map context.
    return;
  }

  if (!goal_handle) {
    // Goal has not been accepted yet, so cancel/reselect actions cannot be issued.
    return;
  }

  const auto current_pose = callbacks.get_current_pose();
  if (!current_pose.has_value()) {
    zero_probe_.reset();
    // Pose uncertainty: defer preemption decision.
    return;
  }

  const auto active_goal_cost_status = params.goal_skip_on_blocked_goal ?
    active_endpoint_cost_status() : std::optional<std::string>{};
  if (active_goal_cost_status) {zero_probe_.reset();}
  if (
    !active_goal_cost_status.has_value() &&
    !params.goal_preemption_enabled &&
    !completion_distance_enabled)
  {
    // Nothing to do when all active-goal update triggers are effectively inactive.
    return;
  }

  if (trigger_source != "map") {
    // Costmap/local-costmap callbacks intentionally skip full frontier reselection work.
    if (active_goal_cost_status.has_value()) {
      active_goal_blocked_reason = *active_goal_cost_status;
    }
    return;
  }

  if (cancel_request_in_progress) {
  // Avoid duplicate cancel requests while previous cancel handshake is in flight.
  return;
} 

if (!active_goal_cost_status.has_value()) {
  active_goal_blocked_reason.reset();
}

  const auto active_goal_point = active_goal_target_point();
  if (!active_goal_point.has_value()) {
    return;
  }
  const double active_goal_distance = std::hypot(
    active_goal_point->first - current_pose->position.x,
    active_goal_point->second - current_pose->position.y);
  std::optional<double> visible_reveal_length;
  // Near-goal completion is independent from visible-gain preemption; it is a close-enough guard.
  const bool revealed_completion_distance_reached =
    !active_goal_cost_status.has_value() &&
    completion_distance_enabled &&
    active_goal_distance <= params.goal_preemption_complete_if_within_m;
  const std::string completion_distance_reason =
    "active frontier considered complete by goal_preemption_complete_if_within_m (distance=" +
    detail::format_meters(active_goal_distance) + ", threshold=" +
    detail::format_meters(params.goal_preemption_complete_if_within_m) + ")";

  if (
    !revealed_completion_distance_reached &&
    !active_goal_cost_status.has_value() &&
    !params.goal_preemption_enabled)
  {
    return;
  }

  if (revealed_completion_distance_reached) {
    zero_probe_.reset();
    distance_completed_frontier = frontier_with_goal_point(
      *active_goal_frontier,
      *active_goal_point);
    request_active_goal_cancel(completion_distance_reason);
    return;
  }

  if (
    !revealed_completion_distance_reached &&
    !active_goal_sent_time_ns.has_value() &&
    !active_goal_cost_status.has_value())
  {
    // Without send timestamp we cannot evaluate time-based visible-gain preemption gate.
    return;
  }

  const int64_t now_ns = callbacks.now_ns();
  const double elapsed = active_goal_sent_time_ns.has_value() ?
    static_cast<double>(now_ns - *active_goal_sent_time_ns) / 1e9 : 0.0;

  // Time-based gate for visible-gain preemption to avoid immediate churn.
  if (
    !revealed_completion_distance_reached &&
    !active_goal_cost_status.has_value() &&
    params.goal_preemption_enabled &&
    elapsed < params.goal_preemption_min_interval_s)
  {
    return;
  }

  // Visible-gain gate is only meaningful on the map-triggered revealed-preemption path.
  const bool visible_gain_gate_active =
    !active_goal_cost_status.has_value() &&
    params.goal_preemption_enabled;
  bool visible_reveal_gain_exhausted = false;

  if (visible_gain_gate_active && !revealed_completion_distance_reached) {
    visible_reveal_length = active_goal_visible_reveal_length();
    if (zero_probe_ && (!visible_reveal_length || *visible_reveal_length != 0.0)) {
      probe_log("GAIN_INVALID");
      zero_probe_.reset();
    }
    if (!visible_reveal_length.has_value()) {
      callbacks.log_warn(
        "Skipping visible reveal gain gate for the active goal; falling back to frontier snapshot reselection");
    } else if (
      map.has_value() &&
      static_cast<double>(frontier_size(*active_goal_frontier)) * map->map().info.resolution <=
      *visible_reveal_length)
    {
      // Small frontier clusters can look fully revealable even with low absolute gain thresholds.
      // If the current visible reveal already covers the whole cluster-size proxy, skip preemption.
      reset_replacement_candidate_tracking();
      return;
    } else if (*visible_reveal_length >= params.goal_preemption_lidar_min_reveal_length_m) {
      // Keep current goal while target pose can still reveal enough unexplored boundary on arrival.
      reset_replacement_candidate_tracking();
      return;
    } else {
      // Low visible gain alone is not enough to preempt; the refreshed frontier snapshot still decides.
      visible_reveal_gain_exhausted = true;
    }
  }

  if (
    visible_reveal_gain_exhausted &&
    last_low_gain_reselection_time_ns.has_value() &&
    params.goal_preemption_min_interval_s > 0.0)
  {
    const double elapsed_since_low_gain_reselection =
      static_cast<double>(now_ns - *last_low_gain_reselection_time_ns) / 1e9;
    if (elapsed_since_low_gain_reselection < params.goal_preemption_min_interval_s) {
      // One fresh map only. Do not advance the regular clock or its stability counter.
      if (!zero_probe_ || map_generation <= zero_probe_->generation ||
        now_ns - zero_probe_->time_ns < 500000000LL) {return;}
      const auto probe = *zero_probe_;
      zero_probe_.reset();
      FrontierSnapshot fresh;
      try {
        fresh = get_frontier_snapshot(*current_pose, params.frontier_candidate_min_goal_distance_m);
      } catch (const std::out_of_range &) {
        probe_log("INVALID_MAP");
        return;
      }
      SuppressionFilterMetadata meta;
      auto candidates = filter_frontiers_for_suppression(fresh.frontiers, &meta);
      filter_no_progress(candidates, meta);
      if (fresh.map_generation != map_generation || fresh.endpoint_input_invalid || candidates.empty() ||
        frontier_exists_in_set(active_goal_frontier, candidates) ||
        !are_frontiers_equivalent(probe.candidate, candidates.front()) ||
        endpoint_cost_status(frontier_position(candidates.front()), "frontier"))
      {
        probe_log("REJECT");
        return;
      }
      probe_log("CONFIRMED");
      tag_ch2_preemption_pending_ = true;
      request_active_goal_cancel(
        "TAG_CH2_PREEMPTION_REQUIRES_TRUSTED_TERMINAL: TAG_CH2_STABLE_REPLACEMENT_REQUIRED");
      return;
    }
  }
  if (visible_reveal_gain_exhausted) {
    zero_probe_.reset();
    last_low_gain_reselection_time_ns = now_ns;
    // A single low-gain observation is not sufficient to cancel the active
    // goal. Continue through the refreshed snapshot so TAG_CH2 can require a
    // stable replacement before entering its trusted-terminal cancel path.
  }

  FrontierSnapshot snapshot;
  try {
    snapshot = get_frontier_snapshot(*current_pose, params.frontier_candidate_min_goal_distance_m);
  } catch (const std::out_of_range & exc) {
    callbacks.log_warn(std::string("Skipping frontier reselection: ") + exc.what());
    return;
  }

  const FrontierSequence & frontiers = snapshot.frontiers;
  SuppressionFilterMetadata suppression_metadata;
  FrontierSequence filtered_frontiers = filter_frontiers_for_suppression(
    frontiers, &suppression_metadata);
  filter_no_progress(filtered_frontiers, suppression_metadata);
  observe_candidate_batch(
    FrontierDecisionExportEvent::PREEMPTION_RESELECTION,
    snapshot,
    filtered_frontiers,
    *current_pose,
    suppression_metadata);
  if (filtered_frontiers.empty() && !frontiers.empty()) {
    reset_replacement_candidate_tracking();
    publish_frontier_markers(filtered_frontiers);
    callbacks.log_info("All replacement frontiers are temporarily suppressed");
    if (active_goal_cost_status.has_value()) {
      // If current goal is blocked and no alternative frontier exists, cancel proactively.
      request_active_goal_cancel(
        *active_goal_cost_status + "; no unsuppressed replacement frontier is available");
    }
    return;
  }

  if (filtered_frontiers.empty()) {
    reset_replacement_candidate_tracking();
    publish_frontier_markers(filtered_frontiers);
    if (active_goal_cost_status.has_value()) {
      // Blocked-goal path cancels proactively when no replacement target exists at all.
      request_active_goal_cancel(
        *active_goal_cost_status + "; no replacement frontier is available");
    }
    return;
  }

  if (
    !revealed_completion_distance_reached &&
    !active_goal_cost_status.has_value() &&
    params.goal_preemption_enabled &&
    frontier_exists_in_set(active_goal_frontier, filtered_frontiers))
  {
    // Snapshot membership remains the final authority for revealed-preemption.
    // If the frontier still exists in the refreshed set, keep the active goal.
    reset_replacement_candidate_tracking();
    publish_frontier_markers(filtered_frontiers);
    callbacks.log_info(
      "PREEMPTION_SKIPPED_ACTIVE_GOAL_VALID dispatch_id=" +
      std::to_string(current_dispatch_id) +
      " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + active_goal_kind +
      " map_generation=" + std::to_string(snapshot.map_generation) +
      " candidate_batch_id=NOT_ASSIGNED");
    return;
  }

  // TAG_CH2 must not cancel merely because a map callback arrived or visible
  // gain fell below its threshold.  The refreshed snapshot is only evidence
  // for whether a replacement may be needed; the actual replacement target
  // is still selected later by the formal TAG_CH2 decision path.
  if (params.tag_ch2_decision_mode == "tag_ch2_refinement" &&
    callbacks.request_tag_ch2_decision)
  {
    publish_frontier_markers(filtered_frontiers);
    const bool blocked_goal_requires_cancel = active_goal_cost_status.has_value();
    const bool stable_replacement = blocked_goal_requires_cancel ||
      has_stable_replacement_candidate(filtered_frontiers);
    if (!stable_replacement) {
      if (params.early_zero_recheck && !first_unstable_seen_) {
        first_unstable_seen_ = true;
        if (visible_reveal_length && *visible_reveal_length == 0.0 &&
          active_goal_distance > 1.0 && replacement_required_hits == 2 &&
          replacement_candidate_hits == 1 && !snapshot.endpoint_input_invalid &&
          goal_state == GoalLifecycleState::ACTIVE && !tag_ch2_preemption_pending_ &&
          !endpoint_cost_status(frontier_position(filtered_frontiers.front()), "frontier"))
        {
          zero_probe_ = ZeroProbe{
            current_dispatch_id, map_generation, now_ns, goal_handle, filtered_frontiers.front()};
          probe_log("ARMED");
        }
      }
      const auto ref = frontier_reference_point(filtered_frontiers.front());
      const auto goal = frontier_position(filtered_frontiers.front());
      callbacks.log_info(
        "PREEMPTION_SKIPPED_NO_STABLE_REPLACEMENT dispatch_id=" +
        std::to_string(current_dispatch_id) +
        " reveal_m=" + (visible_reveal_length ? std::to_string(*visible_reveal_length) : "NA") +
        " remaining_m=" + std::to_string(active_goal_distance) +
        " replacement_ref=" + std::to_string(ref.first) + "," + std::to_string(ref.second) +
        " replacement_goal=" + std::to_string(goal.first) + "," + std::to_string(goal.second) +
        " hits=" + std::to_string(replacement_candidate_hits) +
        " required=" + std::to_string(replacement_required_hits) +
        " candidates=" + std::to_string(filtered_frontiers.size()) +
        " active_dispatch=" +
        std::to_string(current_dispatch_id) +
        " session_id=" + params.tag_ch2_candidate_export_session_id +
        " navigation_opportunity_id=" +
        std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
        " goal_kind=" + active_goal_kind +
        " map_generation=" + std::to_string(snapshot.map_generation) +
        " candidate_batch_id=NOT_ASSIGNED");
      return;
    }
    if (tag_ch2_preemption_pending_ || cancel_request_in_progress) {
      return;
    }
    tag_ch2_preemption_pending_ = true;
    const std::string reason = blocked_goal_requires_cancel ?
      *active_goal_cost_status : "TAG_CH2_STABLE_REPLACEMENT_REQUIRED";
    callbacks.log_info(
      "PREEMPTION_REQUESTED dispatch_id=" + std::to_string(current_dispatch_id) +
      " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + active_goal_kind +
      " map_generation=" + std::to_string(snapshot.map_generation) +
      " candidate_batch_id=NOT_ASSIGNED" +
      " replacement_candidate_stable=true cancel_reason=" + reason);
    request_active_goal_cancel("TAG_CH2_PREEMPTION_REQUIRES_TRUSTED_TERMINAL: " + reason);
    return;
  }

  publish_frontier_markers(filtered_frontiers);
  const auto policy = active_selection_policy();
  if (!policy) {
    callbacks.log_error("Selection policy is unavailable; retaining active goal");
    return;
  }
  auto selection_snapshot = std::make_shared<FrontierSnapshot>(snapshot);
  FrontierSelectionContext selection_context;
  selection_context.identity.session_id = "preemption";
  selection_context.identity.navigation_opportunity_id =
    tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U;
  selection_context.identity.candidate_batch_id = candidate_export_next_batch_id;
  selection_context.identity.decision_attempt_id = selection_request_sequence_ + 1U;
  selection_context.identity.snapshot_generation = static_cast<std::uint64_t>(std::max({
      1, snapshot.map_generation, snapshot.decision_map_generation,
      snapshot.costmap_generation, snapshot.local_costmap_generation}));
  selection_context.identity.request_id = ++selection_request_sequence_;
  active_selection_request_id_ = selection_context.identity.request_id;
  selection_context.robot_pose = *current_pose;
  selection_context.frontier_snapshot = std::move(selection_snapshot);
  selection_context.trigger = SelectionTrigger::PREEMPTION_RESELECTION;
  selection_context.parameter_identity = params.mrtsp_solver + ":" +
    std::to_string(params.dp_solver_candidate_limit) + ":" +
    std::to_string(params.dp_planning_horizon);
  policy->request_selection(
    std::move(selection_context),
    [this, current_pose = *current_pose, active_goal_cost_status,
      visible_reveal_gain_exhausted, visible_reveal_length](PolicySelectionResult result) {
      if (!result.identity.valid() || result.identity.request_id != active_selection_request_id_) {
        callbacks.log_debug("Ignoring stale preemption selection result");
        return;
      }
      active_selection_request_id_ = 0U;
      if (!result.accepted || result.ordered_frontiers.empty() ||
        are_frontier_sequences_equivalent(result.ordered_frontiers, active_goal_frontiers))
      {
        reset_replacement_candidate_tracking();
        return;
      }
      if (!has_stable_replacement_candidate(result.ordered_frontiers)) {
        callbacks.log_debug(
          "Replacement candidate observed but not yet stable; retaining active goal");
        return;
      }
      const std::string reason = active_goal_cost_status.value_or(
        visible_reveal_gain_exhausted && visible_reveal_length.has_value() ?
        "active frontier visible reveal gain exhausted at target pose; preempting to the next frontier" :
        "active frontier no longer appears in the latest frontier snapshot after reveal updates; preempting to the next frontier");
      const std::string prefix = active_goal_cost_status.has_value() ?
        "Skipping blocked frontier goal" : "Preempting active frontier goal";
      pending_frontier_sequence = result.ordered_frontiers;
      pending_frontier_selection_mode = "policy";
      pending_frontier_dispatch_context = prefix + ": " + reason;
      if (goal_in_progress) {
        request_active_goal_cancel("POLICY_PREEMPTION: " + reason);
      } else {
        dispatch_pending_frontier_goal(current_pose);
      }
    });
}

void FrontierExplorerCore::request_frontier_reselection(
  const FrontierSequence & frontier_sequence,
  const geometry_msgs::msg::Pose & current_pose,
  const std::string & selection_mode,
  const std::string & reselection_reason,
  const std::string & goal_update_log_prefix)
{
  if (!exploration_enabled) {
    // Stop clears replacement intent; late reselection work must not recreate it.
    return;
  }

  if (!goal_handle || frontier_sequence.empty()) {
    // Reselection is meaningful only with an active accepted goal and a non-empty replacement.
    return;
  }

  if (!pending_frontier_sequence.empty() &&
    are_frontier_sequences_equivalent(frontier_sequence, pending_frontier_sequence))
  {
    // Keep queue compact by suppressing duplicate pending replacement requests.
    return;
  }

  if (!has_stable_replacement_candidate(frontier_sequence)) {
    // Require repeated observation before replacing active target.
    return;
  }

  pending_frontier_sequence = frontier_sequence;
  pending_frontier_selection_mode = selection_mode;
  pending_frontier_dispatch_context = "reselected";
  callbacks.log_info(
    goal_update_log_prefix + ": " + reselection_reason);
  // Use Nav2's native action preemption path by sending the replacement goal directly.
  // Post-goal settle remains reserved for terminal result paths, not live replacements.
  dispatch_pending_frontier_goal(current_pose);
}

void FrontierExplorerCore::request_active_goal_cancel(const std::string & reason)
{
  // Keep earliest cancel reason; subsequent requests should not erase context.
  if (!pending_cancel_reason.has_value()) {
    pending_cancel_reason = reason;
  }

  if (!goal_handle || cancel_request_in_progress) {
    // Cancel will be attempted later when handle exists and no request is in progress.
    return;
  }

  issue_active_goal_cancel();
}

void FrontierExplorerCore::issue_active_goal_cancel()
{
  if (!goal_handle || cancel_request_in_progress) {
    return;
  }

  const std::string reason = pending_cancel_reason.value_or("Canceling active goal");
  pending_cancel_reason.reset();
  cancel_request_in_progress = true;
  set_goal_state(GoalLifecycleState::CANCELING);
  no_progress_cancel_id_.reset();
  if (reason == "FULL_NAVIGATION_NO_PROGRESS") {no_progress_cancel_id_ = current_dispatch_id;}
  callbacks.log_debug(reason);
  callbacks.log_info(
    "PREEMPTION_EVALUATED dispatch_id=" + std::to_string(current_dispatch_id) +
    " session_id=" + params.tag_ch2_candidate_export_session_id +
    " navigation_opportunity_id=" +
    std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
    " goal_kind=" + active_goal_kind +
    " map_generation=NOT_AVAILABLE candidate_batch_id=NOT_ASSIGNED" +
    " cancel_reason=" + reason);

  const int dispatch_id = current_dispatch_id;
  // Bind cancel response to current dispatch to ignore late/stale acknowledgements.
  goal_handle->cancel_goal_async(
    [this, dispatch_id](bool accepted, const std::string & error_message) {
      cancel_response_callback(dispatch_id, accepted, error_message);
    });
}

void FrontierExplorerCore::cancel_response_callback(
  int dispatch_id,
  bool cancel_accepted,
  const std::string & error_message)
{
  if (dispatch_id != current_dispatch_id) {
    // Ignore cancel responses from superseded goals.
    return;
  }

  if (!cancel_request_in_progress || goal_state != GoalLifecycleState::CANCELING) {
    // Result handling or a newer dispatch may have already closed this cancel path.
    // Late cancel responses must not resurrect an active goal after cleanup.
    return;
  }

  if (!error_message.empty() || !cancel_accepted) {no_progress_cancel_id_.reset();}
  if (!error_message.empty()) {
    cancel_request_in_progress = false;
    tag_ch2_preemption_pending_ = false;
    set_goal_state(GoalLifecycleState::ACTIVE);
    callbacks.log_warn("PREEMPTION_CANCEL_REJECTED dispatch_id=" +
      std::to_string(dispatch_id) + " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + active_goal_kind + " map_generation=NOT_AVAILABLE" +
      " candidate_batch_id=NOT_ASSIGNED error=" + error_message);
    return;
  }

  if (!cancel_accepted) {
    cancel_request_in_progress = false;
    tag_ch2_preemption_pending_ = false;
    set_goal_state(GoalLifecycleState::ACTIVE);
    callbacks.log_warn("PREEMPTION_CANCEL_REJECTED dispatch_id=" +
      std::to_string(dispatch_id) + " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + active_goal_kind + " map_generation=NOT_AVAILABLE" +
      " candidate_batch_id=NOT_ASSIGNED");
    return;
  }

  callbacks.log_info("PREEMPTION_CANCEL_ACCEPTED dispatch_id=" +
    std::to_string(dispatch_id) + " session_id=" + params.tag_ch2_candidate_export_session_id +
    " navigation_opportunity_id=" +
    std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
    " goal_kind=" + active_goal_kind + " map_generation=NOT_AVAILABLE" +
    " candidate_batch_id=NOT_ASSIGNED");
}

bool FrontierExplorerCore::dispatch_pending_frontier_goal(
  const std::optional<geometry_msgs::msg::Pose> & current_pose)
{
  if (!exploration_enabled) {
    return false;
  }

  if (pending_frontier_sequence.empty()) {
    // Nothing queued by preemption/reselection logic.
    return false;
  }

  std::optional<geometry_msgs::msg::Pose> pose = current_pose;
  if (!pose.has_value()) {
    // Keep sequence pending if TF is transiently unavailable; caller retries later.
    pose = callbacks.get_current_pose();
    if (!pose.has_value()) {
      return true;
    }
  }

  const FrontierSequence frontier_sequence = pending_frontier_sequence;
  const std::string selection_mode = pending_frontier_selection_mode.empty() ?
    "mrtsp" : pending_frontier_selection_mode;

  bool rejected = false;
  const bool dispatched = send_frontier_goal(
    frontier_sequence,
    *pose,
    "Sending updated frontier goal (" + selection_mode + "): " +
    describe_frontier(frontier_sequence.front()), false, &rejected);

  if (dispatched || rejected) {
    // A stale replacement must yield to fresh search. Preserve transient server/TF waits.
    if (rejected) {frontier_snapshot.reset();}
    pending_frontier_sequence.clear();
    tag_ch2_preemption_pending_ = false;
    pending_frontier_selection_mode.clear();
    pending_frontier_dispatch_context.clear();
    active_goal_blocked_reason.reset();
    reset_replacement_candidate_tracking();
    clear_post_goal_wait_state();
  }

  return true;
}

void FrontierExplorerCore::handle_exploration_complete(const geometry_msgs::msg::Pose & current_pose)
{
  // A valid, exhausted frontier search closes the wait before any return trip.
  if (completion_return_locked_) {return;}
  completion_return_locked_ = exploration_enabled && requires_known_endpoint();
  all_blocked_since_ns_.reset();
  callbacks.on_exploration_complete();
  request_completion_return(current_pose);
}

void FrontierExplorerCore::poll_completion_return()
{
  if (!completion_retry_at_ns_ || !completion_return_locked_ || !exploration_enabled ||
    shutdown_requested || goal_in_progress || cancel_request_in_progress ||
    goal_state != GoalLifecycleState::IDLE || ours_endgame_action_uncertain_ ||
    return_to_start_completed || callbacks.steady_now_ns() < *completion_retry_at_ns_)
  {
    return;
  }
  completion_retry_at_ns_.reset();
  if (!start_pose) {
    stop_exploration_session("RETURN_TO_START_POSE_MISSING");
    return;
  }
  // A new accepted UUID and SUCCEEDED result are required even if close to home.
  return_to_start_started = true;
  callbacks.log_info("RETURN_RETRY attempt=" + std::to_string(completion_return_retries_));
  send_pose_goal(*start_pose, "return_to_start", std::nullopt, {},
    "Exploration finished, returning to start pose");
}

void FrontierExplorerCore::request_completion_return(const geometry_msgs::msg::Pose & current_pose)
{
  if (return_to_start_completed) {
    return;
  }

  if (!params.return_to_start_on_complete || !start_pose.has_value())
  {
    // Mark completion when return-to-start is disabled (or unavailable) to stop repeated no-frontier scans.
    return_to_start_completed = true;
    return;
  }

  if (is_pose_within_xy_tolerance(current_pose, start_pose->pose)) {
    // Exploration already ended near start; avoid issuing a redundant return goal.
    return_to_start_completed = true;
    callbacks.log_info("Exploration finished at the start pose");
    return;
  }

  if (!return_to_start_started) {
    // Latch this flag before dispatch to prevent duplicate return goals on repeated callbacks.
    return_to_start_started = true;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Exploration finished, returning to start pose: ("
        << start_pose->pose.position.x << ", "
        << start_pose->pose.position.y << ")";

    send_pose_goal(
      *start_pose,
      "return_to_start",
      std::nullopt,
      {},
      oss.str());
  }
}

bool FrontierExplorerCore::is_pose_within_xy_tolerance(
  const geometry_msgs::msg::Pose & current_pose,
  const geometry_msgs::msg::Pose & goal_pose,
  double tolerance) const
{
  // XY-only proximity check intentionally ignores yaw for exploration completion decisions.
  return std::hypot(
    goal_pose.position.x - current_pose.position.x,
    goal_pose.position.y - current_pose.position.y) <= tolerance;
}

bool FrontierExplorerCore::send_pose_goal(
  const geometry_msgs::msg::PoseStamped & goal_pose,
  const std::string & goal_kind,
  const std::optional<FrontierLike> & frontier,
  const FrontierSequence & frontier_sequence,
  const std::string & description, bool * rejected)
{
  if (!exploration_enabled) {
    // Final lifecycle gate for any queued dispatch path that outlives Stop handling.
    return false;
  }

  if (!callbacks.wait_for_action_server(1.0)) {
    // Keep core non-blocking: schedule retry on future updates instead of waiting indefinitely.
    callbacks.log_info(
      "Action '" + params.navigate_to_pose_action_name + "' not ready yet, waiting...");
    if (goal_kind == "return_to_start") {
      return_to_start_started = false;
      if (completion_return_locked_) {stop_exploration_session("RETURN_TO_START_UNAVAILABLE");}
    } else if (goal_kind == "suppressed_return_to_start") {
      suppressed_return_to_start_started = false;
    }
    return false;
  }

  if (frontier && (requires_known_endpoint() || params.goal_skip_on_blocked_goal ||
    goal_kind == "tag_ch2_refinement"))
  {
    const auto & ctx = pending_tag_ch2_dispatch_context_;
    const auto & position = goal_pose.pose.position;
    bool occupied = false;
    const auto failure = goal_pose.header.frame_id != params.global_frame ?
      std::optional<std::string>{"GLOBAL_GRID_FRAME_INVALID"} :
      endpoint_cost_status({position.x, position.y}, "dispatch", ctx ? ctx->decision_id : 0,
        ctx ? ctx->batch_id : 0, &occupied);
    if (failure) {
      if (requires_known_endpoint() && goal_kind == "frontier") {
        const bool transient = transient_endpoint_input(*failure);
        if (rejected) {*rejected = !transient;}
        wait_for_verified_endpoint(transient ? "ENDPOINT_INPUT_INVALID" : "ALL_ENDPOINTS_BLOCKED");
      }
      if (occupied && ctx && is_full_plancost_strategy()) {
        blocked_endpoints_[frontier_position(*frontier)] = {position.x, position.y};
      }
      if (ctx && is_full_plancost_strategy()) {frontier_snapshot.reset();}
      pending_tag_ch2_dispatch_context_.reset();
      return false;
    }
  }
  if (check_endpoint_deadline()) {return false;}
  all_blocked_since_ns_.reset();
  dispatch_goal_request(
    params.navigate_to_pose_action_name,
    goal_pose,
    goal_kind,
    frontier,
    frontier_sequence,
    description);
  return true;
}

bool FrontierExplorerCore::send_frontier_goal(
  const FrontierSequence & frontier_sequence,
  const geometry_msgs::msg::Pose & current_pose,
  const std::string & description,
  bool bypass_min_distance_dispatch, bool * rejected)
{
  if (frontier_sequence.empty()) {
    return false;
  }

  bool transient = false;
  std::size_t dispatch_index = 0U;
  for (; dispatch_index < frontier_sequence.size(); ++dispatch_index) {
    const auto & candidate_frontier = frontier_sequence[dispatch_index];
    if (!params.goal_skip_on_blocked_goal && !requires_known_endpoint()) {
      break;
    }

    const auto cost_status = frontier_cost_status(std::optional<FrontierLike>{candidate_frontier});
    if (!cost_status.has_value()) {
      break;
    }

    transient |= transient_endpoint_input(*cost_status);
    if (!endpoint_log_due()) {continue;}
    callbacks.log_info(
      "Skipping blocked frontier goal before dispatch: " + *cost_status +
      "; " + describe_frontier(candidate_frontier));
  }

  if (dispatch_index >= frontier_sequence.size()) {
    if (requires_known_endpoint()) {
      if (rejected) {*rejected = !transient;}
      wait_for_verified_endpoint(transient ? "ENDPOINT_INPUT_INVALID" : "ALL_ENDPOINTS_BLOCKED");
      return false;
    }
    callbacks.log_info(
      "All selected frontier goals are blocked before dispatch; waiting for updated costmap or frontier data");
    return false;
  }

  FrontierSequence dispatch_sequence;
  dispatch_sequence.reserve(frontier_sequence.size() - dispatch_index);
  for (std::size_t index = dispatch_index; index < frontier_sequence.size(); ++index) {
    dispatch_sequence.push_back(frontier_sequence[index]);
  }

  const auto goal_pose = build_dispatch_goal_pose(
    dispatch_sequence.front(),
    current_pose,
    // An explicit qualified cluster endpoint must not drift to a different free cell.
    bypass_min_distance_dispatch ||
    (requires_known_endpoint() && dispatch_sequence.front().goal_point.has_value()));
  if (debug_outputs_enabled()) {
    callbacks.publish_selected_frontier_pose(goal_pose);
  }
  const std::string dispatch_description = dispatch_index == 0U ?
    description :
    "Sending frontier goal after blocked-goal skip: " + describe_frontier(dispatch_sequence.front());
  // Frontier mode dispatches only the first element from the selected sequence.
  return send_pose_goal(
    goal_pose,
    "frontier",
    dispatch_sequence.front(),
    dispatch_sequence,
    dispatch_description, rejected);
}

void FrontierExplorerCore::dispatch_goal_request(
  const std::string & action_name,
  const geometry_msgs::msg::PoseStamped & goal_pose,
  const std::string & goal_kind,
  const std::optional<FrontierLike> & frontier,
  const FrontierSequence & frontier_sequence,
  const std::string & description)
{
  // Dispatch ids make out-of-order callbacks safe when old and new goals overlap.
  if (goal_in_progress && dispatch_states.find(current_dispatch_id) != dispatch_states.end()) {
    mark_dispatch_state(current_dispatch_id, GoalLifecycleState::SUPERSEDED);
  }

  frontier_terminal_verified_ = false;
  current_dispatch_id += 1;
  const int dispatch_id = current_dispatch_id;

  active_goal_kind = goal_kind;
  active_goal_pose = goal_pose;
  active_goal_frontier = frontier;
  active_goal_frontiers = frontier_sequence;
  active_action_name = action_name;
  mark_dispatch_state(dispatch_id, GoalLifecycleState::SENDING);
  set_goal_state(GoalLifecycleState::SENDING);
  goal_handle.reset();
  // Send timestamp anchors min-interval preemption gating.
  active_goal_sent_time_ns = callbacks.now_ns();
  first_unstable_seen_ = false;
  zero_probe_.reset();
  last_low_gain_reselection_time_ns.reset();
  awaiting_map_refresh = false;
  callbacks.log_info(description);

  dispatch_contexts[dispatch_id] = DispatchContext{
    goal_kind,
    frontier,
    frontier_sequence,
    action_name,
    pending_tag_ch2_dispatch_context_,
  };

  GoalDispatchRequest dispatch_request{
    dispatch_id,
    action_name,
    goal_kind,
    goal_pose,
    frontier,
    frontier_sequence,
    description,
  };
  if (pending_tag_ch2_dispatch_context_) {
    const auto & tag = *pending_tag_ch2_dispatch_context_;
    dispatch_request.tag_ch2_decision = true;
    dispatch_request.tag_ch2_session_id = tag.session_id;
    dispatch_request.tag_ch2_batch_id = tag.batch_id;
    dispatch_request.tag_ch2_decision_id = tag.decision_id;
    dispatch_request.tag_ch2_navigation_opportunity_id = tag.navigation_opportunity_id;
    dispatch_request.tag_ch2_decision_attempt_index = tag.decision_attempt_index;
    dispatch_request.tag_ch2_selected_sequence_index = tag.selected_sequence_index;
    dispatch_request.tag_ch2_selected_source_index = tag.selected_source_index;
    pending_tag_ch2_dispatch_context_.reset();
  }
  callbacks.dispatch_goal_request(dispatch_request);
}

void FrontierExplorerCore::clear_active_goal_state()
{
  no_progress_cancel_id_.reset();
  // Clears all active lifecycle fields after terminal result/cancel.
  set_goal_state(GoalLifecycleState::IDLE);
  goal_handle.reset();
  active_goal_pose.reset();
  active_goal_frontier.reset();
  active_goal_frontiers.clear();
  active_goal_kind.clear();
  active_action_name.clear();
  active_goal_sent_time_ns.reset();
  active_goal_blocked_reason.reset();
  first_unstable_seen_ = false;
  zero_probe_.reset();
  last_low_gain_reselection_time_ns.reset();
  clear_active_goal_progress_state();
  dispatch_states.clear();
  dispatch_contexts.clear();
}

std::optional<FrontierExplorerCore::DispatchContext> FrontierExplorerCore::dispatch_context_for(
  int dispatch_id) const
{
  // Dispatch context is best-effort metadata; stale callbacks may legitimately miss this entry.
  auto it = dispatch_contexts.find(dispatch_id);
  if (it == dispatch_contexts.end()) {
    return std::nullopt;
  }
  return it->second;
}

void FrontierExplorerCore::goal_response_callback(
  int dispatch_id,
  const std::shared_ptr<GoalHandleInterface> & received_goal_handle,
  bool accepted,
  const std::string & error_message)
{
  if (shutdown_requested) {
    // Ignore callbacks after teardown requested.
    return;
  }

  const auto context = dispatch_context_for(dispatch_id);
  if (dispatch_id == current_dispatch_id && !accepted &&
    error_message.rfind("SUBMISSION_UNCERTAIN:", 0U) == 0U) {
    ours_endgame_action_uncertain_ = true;
  }


  if (!accepted) {
    if (dispatch_id != current_dispatch_id) {
      return;
    }

    if (context.has_value() && context->goal_kind == "return_to_start") {
      return_to_start_started = false;
    }
    if (context.has_value() && context->goal_kind == "suppressed_return_to_start") {
      suppressed_return_to_start_started = false;
    }
    if (context.has_value() && is_frontier_navigation_goal_kind(context->goal_kind)) {
      record_failed_frontier_attempt(context->frontier);
    }
    if ((context.has_value() && context->goal_kind == "tag_ch2_refinement") ||
      active_goal_kind == "tag_ch2_refinement")
    {
      if (error_message.rfind("SUBMISSION_UNCERTAIN:", 0U) == 0U) {
        callbacks.log_error("TAG_CH2 action submission uncertain; entering safety block");
        stop_exploration_session("SAFETY_BLOCKED_ACTION_SUBMISSION_UNCERTAIN");
        return;
      }
    }
    clear_active_goal_state();
    if (completion_return_locked_) {
      stop_exploration_session(ours_endgame_action_uncertain_ ?
        "SAFETY_BLOCKED_RETURN_SUBMISSION_UNCERTAIN" : "RETURN_TO_START_REJECTED");
    }
    callbacks.log_error(error_message.empty() ? "Frontier goal was rejected" : error_message);
    return;
  }

  if (dispatch_id != current_dispatch_id) {
    // Late response from superseded dispatch is ignored; Nav2 handles active-goal preemption.
    return;
  }

  goal_handle = received_goal_handle;
  mark_dispatch_state(dispatch_id, GoalLifecycleState::ACTIVE);
  set_goal_state(GoalLifecycleState::ACTIVE);
  if (!exploration_enabled) {
    // Stop has priority over a late goal acceptance.  The reset path may have
    // removed the dispatch context, but the accepted handle still must be
    // canceled before any result can reopen scheduling.
    pending_cancel_reason = "STOP_BEFORE_GOAL_ACCEPTANCE";
    issue_active_goal_cancel();
    return;
  }
  if (context.has_value() && context->goal_kind == "return_to_start") {
    callbacks.log_info("Return-to-start goal accepted");
  } else if (context.has_value() && context->goal_kind == "suppressed_return_to_start") {
    callbacks.log_info("Temporary return-to-start goal accepted while frontiers are suppressed");
  } else {
    callbacks.log_info("Frontier goal accepted");
  }
  navigation_progress_ = {};
  start_active_goal_progress_tracking();

  if (pending_cancel_reason.has_value()) {
    // If cancel was requested while sending, execute cancel immediately after accept.
    issue_active_goal_cancel();
  }
}

void FrontierExplorerCore::get_result_callback(
  int dispatch_id,
  int status,
  int error_code,
  const std::string & error_message,
  const std::string & exception_text)
{
  const auto context = dispatch_context_for(dispatch_id);
  if (dispatch_id == current_dispatch_id && (!exception_text.empty() ||
    (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED &&
    status != action_msgs::msg::GoalStatus::STATUS_CANCELED &&
    status != action_msgs::msg::GoalStatus::STATUS_ABORTED))) {
    // Sticky within this session: losing a result is not proof of cleanup.
    ours_endgame_action_uncertain_ = true;
  }

  const bool accepted_return = goal_handle != nullptr;
  // Cache derived values early so later cleanup cannot invalidate log/context decisions.
  const std::string goal_kind = context.has_value() ? context->goal_kind : "";
  const FrontierSequence frontier_sequence = context.has_value() ? context->frontier_sequence : FrontierSequence{};

  if (exception_text.empty()) {
    if (dispatch_id != current_dispatch_id) {
      // Result belongs to an older superseded dispatch.
      return;
    }

    frontier_terminal_verified_ = accepted_return && is_frontier_navigation_goal_kind(goal_kind) &&
      (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED ||
      status == action_msgs::msg::GoalStatus::STATUS_CANCELED);
    if (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED && goal_kind == "return_to_start") {
      // Return path uses dedicated completion latch consumed by scheduler.
      return_to_start_completed = true;
      callbacks.on_return_to_start_succeeded(dispatch_id);
      callbacks.log_info("Returned to start pose");
    } else if (
      status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED &&
      goal_kind == "suppressed_return_to_start")
    {
      callbacks.log_info("Reached start pose while frontiers remain temporarily suppressed");
    } else if (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
      callbacks.log_info("Frontier goal reached");
    } else if (status == action_msgs::msg::GoalStatus::STATUS_CANCELED) {
      if (exploration_enabled && accepted_return && active_goal_pose && cancel_request_in_progress &&
        no_progress_cancel_id_ == dispatch_id && goal_kind == "tag_ch2_refinement" &&
        is_full_plancost_strategy())
      {
        const auto & p = active_goal_pose->pose.position;
        no_progress_memory_.remember({p.x, p.y}, callbacks.now_ns());
        callbacks.log_info("NO_PROGRESS_MEMORY dispatch_id=" + std::to_string(dispatch_id) +
          " x=" + std::to_string(p.x) + " y=" + std::to_string(p.y));
      }
      // Expected during explicit preemption/cancel paths.
      callbacks.log_debug(goal_kind + " was canceled before completion");
      if (
        is_frontier_navigation_goal_kind(goal_kind) &&
        frontier_suppression_ &&
        frontier_suppression_->progress_timeout_cancel_requested())
      {
        record_failed_frontier_attempt(context.has_value() ? context->frontier : std::optional<FrontierLike>{});
      }
    } else {
      if (goal_kind == "return_to_start") {
        // Failed/aborted return-to-start should permit a future retry.
        return_to_start_started = false;
      } else if (goal_kind == "suppressed_return_to_start") {
        suppressed_return_to_start_started = false;
      }
      if (is_frontier_navigation_goal_kind(goal_kind)) {
        record_failed_frontier_attempt(context.has_value() ? context->frontier : std::optional<FrontierLike>{});
      }
      callbacks.log_warn(
        goal_kind + " finished with status " + detail::status_to_string(status) +
        ", error_code=" + std::to_string(error_code) +
        ", error_msg='" + error_message + "'");
    }
  } else {
    if (dispatch_id != current_dispatch_id) {
      return;
    }

    if (goal_kind == "return_to_start") {
      // Exceptions in result wait path should also reopen return-to-start retry path.
      return_to_start_started = false;
    } else if (goal_kind == "suppressed_return_to_start") {
      suppressed_return_to_start_started = false;
    }
    callbacks.log_error("Failed while waiting for result: " + exception_text);
  }

  if (dispatch_id != current_dispatch_id) {
    // Ignore stale results from superseded dispatches.
    return;
  }

  cancel_request_in_progress = false;
  // Cancel reason must not leak to the next goal lifecycle.
  pending_cancel_reason.reset();
  if (goal_kind == "tag_ch2_refinement" &&
    (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED ||
    status == action_msgs::msg::GoalStatus::STATUS_ABORTED ||
    status == action_msgs::msg::GoalStatus::STATUS_CANCELED) &&
    !tag_ch2_preemption_pending_)
  {
    // Only a trusted terminal callback closes the opportunity.  Sending the
    // request or receiving a goal handle does not reset its local budget.
    tag_ch2_navigation_opportunity_active_ = false;
    tag_ch2_decision_attempt_count_ = 0U;
    tag_ch2_baseline_fallback_pending_ = false;
    tag_ch2_baseline_fallback_used_ = false;
  }
  clear_active_goal_state();

  if (!exploration_enabled) {
    clear_post_goal_wait_state();
    return;
  }

  if (tag_ch2_preemption_pending_) {
    // Preserve the existing opportunity and attempt budget across the old
    // goal's terminal callback.  The next request is the sole TAG_CH2
    // preemption continuation and uses the normal decision identity path.
    tag_ch2_preemption_pending_ = false;
    clear_post_goal_wait_state();
    callbacks.log_info("PREEMPTION_TRUSTED_TERMINAL dispatch_id=" +
      std::to_string(dispatch_id) + " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + goal_kind + " map_generation=NOT_AVAILABLE" +
      " candidate_batch_id=NOT_ASSIGNED");
    callbacks.log_info("PREEMPTION_CONTINUATION_REQUESTED dispatch_id=" +
      std::to_string(dispatch_id) + " session_id=" + params.tag_ch2_candidate_export_session_id +
      " navigation_opportunity_id=" +
      std::to_string(tag_ch2_navigation_opportunity_active_ ? tag_ch2_navigation_opportunity_id_ : 0U) +
      " goal_kind=" + goal_kind + " map_generation=NOT_AVAILABLE" +
      " candidate_batch_id=NOT_ASSIGNED");
    try_send_next_goal();
    return;
  }

  if (completion_return_locked_ && goal_kind == "return_to_start") {
    if (return_to_start_completed) {return;}
    if (!accepted_return || ours_endgame_action_uncertain_ || !exception_text.empty()) {
      stop_exploration_session("SAFETY_BLOCKED_RETURN_RESULT_UNCERTAIN");
    } else if (status != action_msgs::msg::GoalStatus::STATUS_ABORTED) {
      stop_exploration_session("RETURN_TO_START_CANCELED");
    } else if (completion_return_retries_ >= 2) {
      stop_exploration_session("RETURN_TO_START_ABORTED");
    } else {
      ++completion_return_retries_;
      completion_retry_at_ns_ = callbacks.steady_now_ns() +
        completion_return_retries_ * 1'000'000'000LL;
      callbacks.log_warn("RETURN_RETRY_SCHEDULED aborted_dispatch=" +
        std::to_string(dispatch_id) + " delay_s=" + std::to_string(completion_return_retries_));
    }
    return;
  }

  // Replacement/preemption dispatch should never be blocked by the normal post-goal cooldown.
  if (!pending_frontier_sequence.empty()) {
    if (dispatch_pending_frontier_goal()) {
      return;
    }
  }

  if (!is_frontier_navigation_goal_kind(goal_kind)) {
    clear_post_goal_wait_state();
    return;
  }

  if (params.post_goal_settle_enabled) {
    start_post_goal_settle();
    return;
  }

  clear_post_goal_wait_state();
  try_send_next_goal();
}

void FrontierExplorerCore::feedback_callback(
  double distance_remaining, int dispatch_id, NavigationProgress::Sample sample)
{
  if (dispatch_id != current_dispatch_id) {
    // Ignore feedback from stale dispatches.
    return;
  }

  if (exploration_enabled && is_full_plancost_strategy() &&
    active_goal_kind == "tag_ch2_refinement" && goal_state == GoalLifecycleState::ACTIVE &&
    goal_handle && !tag_ch2_preemption_pending_ && !cancel_request_in_progress &&
    !pending_cancel_reason && navigation_progress_.update(callbacks.now_ns(), distance_remaining, sample))
  {
    frontier_snapshot.reset();
    tag_ch2_preemption_pending_ = true;
    request_active_goal_cancel("FULL_NAVIGATION_NO_PROGRESS");
    return;
  }
  note_active_goal_progress(distance_remaining);

  std::ostringstream oss;
  // Keep distance precision stable to ease visual comparison in debug logs.
  oss << std::fixed << std::setprecision(3)
      << "Distance remaining: " << distance_remaining;
  callbacks.log_debug(oss.str());
}

void FrontierExplorerCore::publish_frontier_markers(const FrontierSequence & frontiers)
{
  const auto signature = frontier_signature(frontiers);
  if (last_published_frontier_signature.has_value() &&
    *last_published_frontier_signature == signature)
  {
    // Skip duplicate publish to reduce RViz/topic noise.
    return;
  }

  callbacks.publish_frontier_markers(frontiers);
  last_published_frontier_signature = signature;
}

void FrontierExplorerCore::request_shutdown()
{
  // Prevent future callback-side state transitions and release current goal handle.
  shutdown_requested = true;
  goal_handle.reset();
}

}  // namespace frontier_exploration_ros2
