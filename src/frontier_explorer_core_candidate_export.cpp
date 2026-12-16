/*
Copyright 2026 Mert Guler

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

#include <exception>
#include <stdexcept>
#include <string>

namespace frontier_exploration_ros2
{

FrontierExportParameterSnapshot FrontierExplorerCore::candidate_export_parameters() const
{
  FrontierExportParameterSnapshot result;
  result.frontier_map_optimization_enabled = params.frontier_map_optimization_enabled;
  result.sigma_s = params.sigma_s;
  result.sigma_r = params.sigma_r;
  result.dilation_kernel_radius_cells = params.dilation_kernel_radius_cells;
  result.occ_threshold = params.occ_threshold;
  result.min_frontier_size_cells = params.min_frontier_size_cells;
  result.frontier_candidate_min_goal_distance_m =
    params.frontier_candidate_min_goal_distance_m;
  result.frontier_selection_min_distance = params.frontier_selection_min_distance;
  result.frontier_visit_tolerance = params.frontier_visit_tolerance;
  result.escape_enabled = params.escape_enabled;
  result.sensor_effective_range_m = params.sensor_effective_range_m;
  result.weight_distance_wd = params.weight_distance_wd;
  result.weight_gain_ws = params.weight_gain_ws;
  result.max_linear_speed_vmax = params.max_linear_speed_vmax;
  result.max_angular_speed_wmax = params.max_angular_speed_wmax;
  result.mrtsp_solver = params.mrtsp_solver;
  result.dp_solver_candidate_limit = params.dp_solver_candidate_limit;
  result.dp_planning_horizon = params.dp_planning_horizon;
  result.frontier_suppression_enabled = params.frontier_suppression_enabled;
  result.frontier_suppression_attempt_threshold =
    params.frontier_suppression_attempt_threshold;
  result.frontier_suppression_base_size_m = params.frontier_suppression_base_size_m;
  result.frontier_suppression_expansion_size_m =
    params.frontier_suppression_expansion_size_m;
  result.frontier_suppression_timeout_s = params.frontier_suppression_timeout_s;
  result.frontier_suppression_no_progress_timeout_s =
    params.frontier_suppression_no_progress_timeout_s;
  result.frontier_suppression_progress_epsilon_m =
    params.frontier_suppression_progress_epsilon_m;
  result.frontier_suppression_startup_grace_period_s =
    params.frontier_suppression_startup_grace_period_s;
  result.frontier_suppression_max_attempt_records =
    params.frontier_suppression_max_attempt_records;
  result.frontier_suppression_max_regions = params.frontier_suppression_max_regions;
  result.goal_preemption_enabled = params.goal_preemption_enabled;
  result.goal_skip_on_blocked_goal = params.goal_skip_on_blocked_goal;
  result.goal_preemption_min_interval_s = params.goal_preemption_min_interval_s;
  result.goal_preemption_lidar_range_m = params.goal_preemption_lidar_range_m;
  result.goal_preemption_lidar_fov_deg = params.goal_preemption_lidar_fov_deg;
  result.goal_preemption_lidar_ray_step_deg = params.goal_preemption_lidar_ray_step_deg;
  result.goal_preemption_complete_if_within_m =
    params.goal_preemption_complete_if_within_m;
  result.goal_preemption_lidar_min_reveal_length_m =
    params.goal_preemption_lidar_min_reveal_length_m;
  result.goal_preemption_lidar_yaw_offset_deg =
    params.goal_preemption_lidar_yaw_offset_deg;
  result.global_frame = params.global_frame;
  result.robot_base_frame = params.robot_base_frame;
  result.fingerprint_fnv1a64 = candidate_export_parameter_fingerprint(result);
  return result;
}

void FrontierExplorerCore::observe_candidate_batch(
  FrontierDecisionExportEvent event,
  const FrontierSnapshot & snapshot,
  const FrontierSequence & filtered_frontiers,
  const geometry_msgs::msg::Pose & robot_pose,
  const SuppressionFilterMetadata & suppression_metadata) noexcept
{
  if (!params.tag_ch2_candidate_export_enabled || !callbacks.publish_candidate_batch) {
    return;
  }

  try {
    FrontierDecisionBatchObservation observation;
    observation.session_id = params.tag_ch2_candidate_export_session_id;
    observation.batch_id = candidate_export_next_batch_id++;
    tag_ch2_last_exported_batch_id_ = observation.batch_id;
    observation.generated_at_ns = suppression_metadata.evaluated_at_ns;
    observation.event = event;
    observation.outcome = !filtered_frontiers.empty() ?
      FrontierDecisionExportOutcome::CANDIDATES_AVAILABLE :
      snapshot.frontiers.empty() ? FrontierDecisionExportOutcome::NO_CANDIDATES :
      FrontierDecisionExportOutcome::ALL_SUPPRESSED;
    observation.suppression_filter_executed = true;
    observation.suppression_enabled = params.frontier_suppression_enabled;
    observation.suppression_runtime_active = suppression_metadata.runtime_active;
    observation.candidates_before_suppression = snapshot.frontiers.size();
    observation.candidates_after_suppression = filtered_frontiers.size();
    observation.map_generation = snapshot.map_generation;
    observation.decision_map_generation = snapshot.decision_map_generation;
    observation.costmap_generation = snapshot.costmap_generation;
    observation.local_costmap_generation = snapshot.local_costmap_generation;
    observation.robot_map_cell = snapshot.robot_map_cell;
    observation.search_min_goal_distance = snapshot.min_goal_distance;
    observation.robot_pose = robot_pose;
    const auto pose_metadata = callbacks.get_current_pose_metadata ?
      callbacks.get_current_pose_metadata() : std::optional<FrontierRobotPoseMetadata>{};
    observation.robot_pose_frame_id = pose_metadata ?
      pose_metadata->frame_id : params.global_frame;
    observation.robot_pose_timestamp_ns = pose_metadata ?
      pose_metadata->timestamp_ns : suppression_metadata.evaluated_at_ns;
    observation.robot_pose_source = pose_metadata ? pose_metadata->source :
      "main_frontier_explorer callbacks.get_current_pose (timestamp unavailable; export time used)";
    observation.parameters = candidate_export_parameters();
    if (suppression_metadata.retained_source_indices.size() != filtered_frontiers.size()) {
      throw std::logic_error("suppression source-index metadata size mismatch");
    }
    observation.candidates.reserve(filtered_frontiers.size());
    for (std::size_t index = 0U; index < filtered_frontiers.size(); ++index) {
      const std::size_t pre_suppression_source_index =
        suppression_metadata.retained_source_indices[index];
      if (pre_suppression_source_index >= snapshot.frontiers.size()) {
        throw std::logic_error("suppression source index is outside the frontier snapshot");
      }
      observation.candidates.push_back(
        {index, pre_suppression_source_index, filtered_frontiers[index]});
    }
    callbacks.publish_candidate_batch(observation);
  } catch (const std::exception & error) {
    try {
      callbacks.log_error(
        std::string("TAG_CH2 candidate export failed without affecting selection: ") +
        error.what());
    } catch (...) {
      // Observation and logging failures must never escape into decision control.
    }
  } catch (...) {
    try {
      callbacks.log_error(
        "TAG_CH2 candidate export failed with an unknown error without affecting selection");
    } catch (...) {
      // Observation and logging failures must never escape into decision control.
    }
  }
}

}  // namespace frontier_exploration_ros2
