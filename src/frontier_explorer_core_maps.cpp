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

namespace frontier_exploration_ros2
{
namespace
{

bool same_costmap_search_input(
  const std::optional<OccupancyGrid2d> & previous,
  const OccupancyGrid2d & next)
{
  if (!previous.has_value() || !previous->valid() || !next.valid()) {
    return false;
  }

  const auto & previous_map = previous->map();
  const auto & next_map = next.map();
  const auto & previous_info = previous_map.info;
  const auto & next_info = next_map.info;

  return (
    previous_info.width == next_info.width &&
    previous_info.height == next_info.height &&
    previous_info.resolution == next_info.resolution &&
    previous_info.origin.position.x == next_info.origin.position.x &&
    previous_info.origin.position.y == next_info.origin.position.y &&
    previous_info.origin.orientation.x == next_info.origin.orientation.x &&
    previous_info.origin.orientation.y == next_info.origin.orientation.y &&
    previous_info.origin.orientation.z == next_info.origin.orientation.z &&
    previous_info.origin.orientation.w == next_info.origin.orientation.w &&
    previous_map.data == next_map.data);
}

}  // namespace

void FrontierExplorerCore::refresh_decision_map()
{
  if (requires_known_endpoint() && map && !valid_endpoint_grid(*map, params.global_frame)) {
    endpoint_raw_map_.reset();
    decision_map_dirty = true;
    frontier_snapshot.reset();
    return;
  }
  if (!map.has_value()) {
    return;
  }

  const auto previous_decision_map_msg = decision_map_msg;
  const DecisionMapBuildStatus status = build_decision_map(
    *map,
    decision_map_config(),
    decision_map_workspace);
  decision_map_msg = decision_map_workspace.optimized_map_msg;
  if (requires_known_endpoint()) {
    endpoint_raw_map_ = map;  // Immutable message used for this build, even on a cache hit.
    endpoint_raw_generation_ = map_generation;
  }
  if (
    !decision_map.has_value() ||
    previous_decision_map_msg != decision_map_msg ||
    status.geometry_changed)
  {
    decision_map = OccupancyGrid2d(decision_map_msg);
  }

  if (status.output_changed || !decision_map.has_value()) {
    decision_map_generation += 1;
    decision_map_cache_misses += 1;
    frontier_snapshot.reset();
    decision_map_dirty = false;
    if (debug_outputs_enabled() && decision_map_msg) {
      callbacks.publish_optimized_map(*decision_map_msg);
      callbacks.log_debug(
        "decision_map: miss, raw_generation=" + std::to_string(map_generation) +
        ", decision_generation=" + std::to_string(decision_map_generation) +
        ", optimization_enabled=" +
        std::string(frontier_map_optimization_enabled() ? "true" : "false"));
    }
    return;
  }

  decision_map_cache_hits += 1;
  decision_map_dirty = false;
  if (debug_outputs_enabled()) {
    callbacks.log_debug(
      "decision_map: hit, raw_generation=" + std::to_string(map_generation) +
      ", decision_generation=" + std::to_string(decision_map_generation) +
      ", optimization_enabled=" +
      std::string(frontier_map_optimization_enabled() ? "true" : "false"));
  }
}

// All scheduler callbacks run in the node's mutually exclusive callback group.
// Consume the geometry token once, before re-entering normal decision admission.
bool FrontierExplorerCore::wake_geometry_if_ready()
{
  if (!geometry_wake_pending_ || !tag_ch2_recovery_waiting_ || !exploration_enabled ||
    goal_in_progress || tag_ch2_waiting_decision_ || !map || !costmap ||
    map_generation <= requested_map_generation_ || cost_receives_ <= requested_cost_receives_) {
    return false;
  }
  const auto & a = map->map();
  const auto & b = costmap->map();
  if (a.header.frame_id.empty() || a.header.frame_id != b.header.frame_id ||
    !a.info.width || !a.info.height || a.info.width != b.info.width ||
    a.info.height != b.info.height || !(a.info.resolution > 0.0) ||
    a.info.resolution != b.info.resolution || a.info.origin != b.info.origin ||
    a.data.size() != static_cast<size_t>(a.info.width) * a.info.height ||
    b.data.size() != a.data.size()) {return false;}
  set_tag_ch2_recovery_waiting(false);
  if (callbacks.cancel_tag_ch2_recovery_timer) {callbacks.cancel_tag_ch2_recovery_timer();}
  callbacks.log_info("CH2_TIMING phase=geometry_wake ns=" +
    std::to_string(callbacks.steady_now_ns()));
  try_send_next_goal();
  return true;
}

void FrontierExplorerCore::ingestRawMapUpdate(const OccupancyGrid2d & map_msg)
{
  observe_endgame_progress(map_msg);
  map = map_msg;
  map_generation += 1;
  decision_map_dirty = true;
}

bool FrontierExplorerCore::active_frontier_goal_in_progress() const
{
  return goal_in_progress && is_frontier_navigation_goal_kind(active_goal_kind);
}

void FrontierExplorerCore::commit_deferred_costmap_search_input_updates()
{
  bool committed_update = false;

  if (pending_costmap_search_input_update) {
    costmap_generation += 1;
    pending_costmap_search_input_update = false;
    committed_update = true;
  }

  if (pending_local_costmap_search_input_update) {
    local_costmap_generation += 1;
    pending_local_costmap_search_input_update = false;
    committed_update = true;
  }

  if (committed_update) {
    frontier_snapshot.reset();
    raw_frontier_debug_cache.reset();
  }
}

void FrontierExplorerCore::handleUrgentRawMapUpdateForActiveGoal()
{
  // if (goal_in_progress && is_frontier_navigation_goal_kind(active_goal_kind)) {
  //   consider_preempt_active_goal("map");
  //   return;
  // }

  if (goal_in_progress && active_goal_kind == "suppressed_return_to_start") {
    consider_cancel_suppressed_return_to_start();
  }
}

void FrontierExplorerCore::processPendingMapUpdate()
{
  if (wake_geometry_if_ready()) {return;}
  const bool had_dirty_map = decision_map_dirty;

  // if (decision_map_dirty) {
  //   refresh_decision_map();
  // }

  if (goal_in_progress) {
    if (had_dirty_map && is_frontier_navigation_goal_kind(active_goal_kind)) {
      consider_preempt_active_goal("map");
    } 
    
    else if (had_dirty_map && active_goal_kind == "suppressed_return_to_start") {
      consider_cancel_suppressed_return_to_start();
    }

    return;
  }

  if (!had_dirty_map) {
    return;
  }

  try_send_next_goal();
}

void FrontierExplorerCore::occupancyGridCallback(const OccupancyGrid2d & map_msg)
{
  ingestRawMapUpdate(map_msg);
  refresh_decision_map();
  if (wake_geometry_if_ready()) {return;}
  if (goal_in_progress && is_frontier_navigation_goal_kind(active_goal_kind)) {
    // While navigating a frontier, map updates are routed through preemption policy first.
    consider_preempt_active_goal("map");
    return;
  }
  if (goal_in_progress && active_goal_kind == "suppressed_return_to_start") {
    consider_cancel_suppressed_return_to_start();
    return;
  }
  try_send_next_goal();
}

void FrontierExplorerCore::costmapCallback(const OccupancyGrid2d & map_msg)
{
  if (active_frontier_goal_in_progress()) {
    costmap = map_msg;
    pending_costmap_search_input_update = true;

    const auto active_goal_cost_status = params.goal_skip_on_blocked_goal ?
      active_endpoint_cost_status() : std::optional<std::string>{};

    if (active_goal_cost_status.has_value()) {
      active_goal_blocked_reason = *active_goal_cost_status;
      request_active_goal_cancel(*active_goal_cost_status);
    } else {
      active_goal_blocked_reason.reset();
    }

    return;
  }

  if (goal_in_progress && active_goal_kind == "suppressed_return_to_start") {
    costmap = map_msg;
    pending_costmap_search_input_update = true;
    consider_cancel_suppressed_return_to_start();
    return;
  }

  ++cost_receives_;
  const bool costmap_changed = !same_costmap_search_input(costmap, map_msg) ||
    (requires_known_endpoint() && costmap->map().header.frame_id != map_msg.map().header.frame_id);
  costmap = map_msg;

  if (costmap_changed) {
    pending_costmap_search_input_update = true;
  }

  commit_deferred_costmap_search_input_updates();
  if (wake_geometry_if_ready()) {return;}

  if (params.map_processing_rate_hz <= 0.0 || !decision_map_dirty) {
    try_send_next_goal();
  }
}

void FrontierExplorerCore::localCostmapCallback(const OccupancyGrid2d & map_msg)
{
  if (active_frontier_goal_in_progress()) {
    local_costmap = map_msg;
    pending_local_costmap_search_input_update = true;

    const auto active_goal_cost_status = params.goal_skip_on_blocked_goal ?
      active_endpoint_cost_status() : std::optional<std::string>{};

    if (active_goal_cost_status.has_value()) {
      active_goal_blocked_reason = *active_goal_cost_status;
      request_active_goal_cancel(*active_goal_cost_status);
    } else {
      active_goal_blocked_reason.reset();
    }

    return;
  }

  if (goal_in_progress && active_goal_kind == "suppressed_return_to_start") {
    local_costmap = map_msg;
    pending_local_costmap_search_input_update = true;
    consider_cancel_suppressed_return_to_start();
    return;
  }

  const bool local_costmap_changed = !same_costmap_search_input(local_costmap, map_msg);
  local_costmap = map_msg;

  if (local_costmap_changed) {
    pending_local_costmap_search_input_update = true;
  }

  commit_deferred_costmap_search_input_updates();

  if (params.map_processing_rate_hz <= 0.0 || !decision_map_dirty) {
    try_send_next_goal();
  }
}

}  // namespace frontier_exploration_ros2
