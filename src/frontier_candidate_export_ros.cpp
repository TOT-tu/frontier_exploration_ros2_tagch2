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

#include "frontier_exploration_ros2/frontier_candidate_export_ros.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace frontier_exploration_ros2
{
namespace
{

builtin_interfaces::msg::Time to_ros_time(std::int64_t nanoseconds)
{
  builtin_interfaces::msg::Time result;
  if (nanoseconds <= 0) {
    return result;
  }
  constexpr std::int64_t billion = 1000000000LL;
  const std::int64_t seconds = nanoseconds / billion;
  result.sec = static_cast<std::int32_t>(std::min<std::int64_t>(
      seconds, std::numeric_limits<std::int32_t>::max()));
  result.nanosec = seconds > std::numeric_limits<std::int32_t>::max() ?
    999999999U : static_cast<std::uint32_t>(nanoseconds % billion);
  return result;
}

geometry_msgs::msg::Point point(const std::pair<double, double> & value)
{
  geometry_msgs::msg::Point result;
  result.x = value.first;
  result.y = value.second;
  return result;
}

msg::TagCh2FrontierExportParameters parameters(
  const FrontierExportParameterSnapshot & source)
{
  msg::TagCh2FrontierExportParameters result;
  result.schema_version = source.schema_version;
  result.frontier_map_optimization_enabled = source.frontier_map_optimization_enabled;
  result.sigma_s = source.sigma_s;
  result.sigma_r = source.sigma_r;
  result.dilation_kernel_radius_cells = source.dilation_kernel_radius_cells;
  result.occ_threshold = source.occ_threshold;
  result.min_frontier_size_cells = source.min_frontier_size_cells;
  result.frontier_candidate_min_goal_distance_m =
    source.frontier_candidate_min_goal_distance_m;
  result.frontier_selection_min_distance = source.frontier_selection_min_distance;
  result.frontier_visit_tolerance = source.frontier_visit_tolerance;
  result.escape_enabled = source.escape_enabled;
  result.sensor_effective_range_m = source.sensor_effective_range_m;
  result.weight_distance_wd = source.weight_distance_wd;
  result.weight_gain_ws = source.weight_gain_ws;
  result.max_linear_speed_vmax = source.max_linear_speed_vmax;
  result.max_angular_speed_wmax = source.max_angular_speed_wmax;
  result.mrtsp_solver = source.mrtsp_solver;
  result.dp_solver_candidate_limit = static_cast<std::uint32_t>(source.dp_solver_candidate_limit);
  result.dp_planning_horizon = static_cast<std::uint32_t>(source.dp_planning_horizon);
  result.frontier_suppression_enabled = source.frontier_suppression_enabled;
  result.frontier_suppression_attempt_threshold = source.frontier_suppression_attempt_threshold;
  result.frontier_suppression_base_size_m = source.frontier_suppression_base_size_m;
  result.frontier_suppression_expansion_size_m = source.frontier_suppression_expansion_size_m;
  result.frontier_suppression_timeout_s = source.frontier_suppression_timeout_s;
  result.frontier_suppression_no_progress_timeout_s =
    source.frontier_suppression_no_progress_timeout_s;
  result.frontier_suppression_progress_epsilon_m =
    source.frontier_suppression_progress_epsilon_m;
  result.frontier_suppression_startup_grace_period_s =
    source.frontier_suppression_startup_grace_period_s;
  result.frontier_suppression_max_attempt_records =
    source.frontier_suppression_max_attempt_records;
  result.frontier_suppression_max_regions = source.frontier_suppression_max_regions;
  result.goal_preemption_enabled = source.goal_preemption_enabled;
  result.goal_skip_on_blocked_goal = source.goal_skip_on_blocked_goal;
  result.goal_preemption_min_interval_s = source.goal_preemption_min_interval_s;
  result.goal_preemption_lidar_range_m = source.goal_preemption_lidar_range_m;
  result.goal_preemption_lidar_fov_deg = source.goal_preemption_lidar_fov_deg;
  result.goal_preemption_lidar_ray_step_deg = source.goal_preemption_lidar_ray_step_deg;
  result.goal_preemption_complete_if_within_m = source.goal_preemption_complete_if_within_m;
  result.goal_preemption_lidar_min_reveal_length_m =
    source.goal_preemption_lidar_min_reveal_length_m;
  result.goal_preemption_lidar_yaw_offset_deg = source.goal_preemption_lidar_yaw_offset_deg;
  result.global_frame = source.global_frame;
  result.robot_base_frame = source.robot_base_frame;
  result.fingerprint_fnv1a64 = source.fingerprint_fnv1a64;
  return result;
}

}  // namespace

msg::TagCh2FrontierBatch to_ros_message(
  const FrontierDecisionBatchObservation & observation,
  const std::string & source_revision)
{
  msg::TagCh2FrontierBatch result;
  result.header.stamp = to_ros_time(observation.generated_at_ns);
  result.header.frame_id = observation.robot_pose_frame_id;
  result.schema_version = observation.schema_version;
  result.source_revision = source_revision;
  result.source_kind = "MAIN_FRONTIER_EXPLORER_POST_SUPPRESSION";
  result.session_id = observation.session_id;
  result.batch_id = observation.batch_id;
  result.event_type = static_cast<std::uint8_t>(observation.event);
  result.outcome = static_cast<std::uint8_t>(observation.outcome);
  result.suppression_filter_executed = observation.suppression_filter_executed;
  result.suppression_enabled = observation.suppression_enabled;
  result.suppression_runtime_active = observation.suppression_runtime_active;
  result.candidates_before_suppression = static_cast<std::uint32_t>(
    observation.candidates_before_suppression);
  result.candidates_after_suppression = static_cast<std::uint32_t>(
    observation.candidates_after_suppression);
  result.map_generation = observation.map_generation;
  result.decision_map_generation = observation.decision_map_generation;
  result.costmap_generation = observation.costmap_generation;
  result.local_costmap_generation = observation.local_costmap_generation;
  result.robot_map_cell_x = observation.robot_map_cell.first;
  result.robot_map_cell_y = observation.robot_map_cell.second;
  result.search_min_goal_distance = observation.search_min_goal_distance;
  result.robot_pose = observation.robot_pose;
  result.robot_pose_stamp = to_ros_time(observation.robot_pose_timestamp_ns);
  result.robot_pose_source = observation.robot_pose_source;
  result.parameters = parameters(observation.parameters);
  result.candidates.reserve(observation.candidates.size());
  for (const auto & source : observation.candidates) {
    msg::TagCh2FrontierCandidate candidate;
    candidate.source_index = static_cast<std::uint32_t>(source.source_index);
    candidate.pre_suppression_source_index = static_cast<std::uint32_t>(
      source.pre_suppression_source_index);
    candidate.centroid = point(source.candidate.centroid);
    candidate.center_point = point(source.candidate.center_point);
    candidate.center_cell_x = source.candidate.center_cell.first;
    candidate.center_cell_y = source.candidate.center_cell.second;
    candidate.start_world_point = point(source.candidate.start_world_point);
    candidate.start_cell_x = source.candidate.start_cell.first;
    candidate.start_cell_y = source.candidate.start_cell.second;
    candidate.has_goal_point = source.candidate.goal_point.has_value();
    if (source.candidate.goal_point) {
      candidate.goal_point = point(*source.candidate.goal_point);
    }
    candidate.size = source.candidate.size;
    candidate.has_visible_reveal_bounds = source.candidate.visible_reveal_bounds.has_value();
    if (source.candidate.visible_reveal_bounds) {
      candidate.visible_min_x = source.candidate.visible_reveal_bounds->min_x;
      candidate.visible_min_y = source.candidate.visible_reveal_bounds->min_y;
      candidate.visible_max_x = source.candidate.visible_reveal_bounds->max_x;
      candidate.visible_max_y = source.candidate.visible_reveal_bounds->max_y;
    }
    candidate.has_robot_center_distance_m =
      source.candidate.robot_center_distance_m.has_value();
    if (source.candidate.robot_center_distance_m) {
      candidate.robot_center_distance_m = *source.candidate.robot_center_distance_m;
    }
    result.candidates.push_back(std::move(candidate));
  }
  return result;
}

}  // namespace frontier_exploration_ros2
