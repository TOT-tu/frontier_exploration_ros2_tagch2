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

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include "frontier_exploration_ros2/frontier_types.hpp"

namespace frontier_exploration_ros2
{

constexpr std::uint32_t kTagCh2FrontierExportSchemaVersion = 2U;
constexpr std::uint32_t kTagCh2FrontierParameterSchemaVersion = 1U;

enum class FrontierDecisionExportEvent : std::uint8_t
{
  NORMAL_SELECTION = 1U,
  ESCAPE_SELECTION = 2U,
  PREEMPTION_RESELECTION = 3U,
  SUPPRESSION_CLEARED_RESELECTION = 4U,
};

enum class FrontierDecisionExportOutcome : std::uint8_t
{
  CANDIDATES_AVAILABLE = 1U,
  NO_CANDIDATES = 2U,
  ALL_SUPPRESSED = 3U,
};

// Normalized parameters that affect frontier extraction, decision-map generation,
// suppression, ordering, or reselection. The fingerprint covers every field here.
struct FrontierExportParameterSnapshot
{
  std::uint32_t schema_version{kTagCh2FrontierParameterSchemaVersion};
  bool frontier_map_optimization_enabled{true};
  double sigma_s{0.0};
  double sigma_r{0.0};
  int dilation_kernel_radius_cells{0};
  int occ_threshold{0};
  int min_frontier_size_cells{0};
  double frontier_candidate_min_goal_distance_m{0.0};
  double frontier_selection_min_distance{0.0};
  double frontier_visit_tolerance{0.0};
  bool escape_enabled{false};
  double sensor_effective_range_m{0.0};
  double weight_distance_wd{0.0};
  double weight_gain_ws{0.0};
  double max_linear_speed_vmax{0.0};
  double max_angular_speed_wmax{0.0};
  std::string mrtsp_solver;
  std::size_t dp_solver_candidate_limit{0U};
  std::size_t dp_planning_horizon{0U};
  bool frontier_suppression_enabled{false};
  int frontier_suppression_attempt_threshold{0};
  double frontier_suppression_base_size_m{0.0};
  double frontier_suppression_expansion_size_m{0.0};
  double frontier_suppression_timeout_s{0.0};
  double frontier_suppression_no_progress_timeout_s{0.0};
  double frontier_suppression_progress_epsilon_m{0.0};
  double frontier_suppression_startup_grace_period_s{0.0};
  int frontier_suppression_max_attempt_records{0};
  int frontier_suppression_max_regions{0};
  bool goal_preemption_enabled{false};
  bool goal_skip_on_blocked_goal{false};
  double goal_preemption_min_interval_s{0.0};
  double goal_preemption_lidar_range_m{0.0};
  double goal_preemption_lidar_fov_deg{0.0};
  double goal_preemption_lidar_ray_step_deg{0.0};
  double goal_preemption_complete_if_within_m{0.0};
  double goal_preemption_lidar_min_reveal_length_m{0.0};
  double goal_preemption_lidar_yaw_offset_deg{0.0};
  std::string global_frame;
  std::string robot_base_frame;
  std::uint64_t fingerprint_fnv1a64{0U};
};

struct FrontierDecisionCandidateObservation
{
  // Dense identity within the exported post-suppression batch.
  std::size_t source_index{0U};
  // Position in the pre-suppression FrontierSnapshot for auditability.
  std::size_t pre_suppression_source_index{0U};
  FrontierCandidate candidate;
};

struct FrontierRobotPoseMetadata
{
  std::string frame_id;
  std::int64_t timestamp_ns{0};
  std::string source;
};

// Immutable copy passed to an optional observation callback after the main
// suppression policy and before any selection or ordering operation.
struct FrontierDecisionBatchObservation
{
  std::uint32_t schema_version{kTagCh2FrontierExportSchemaVersion};
  std::string session_id;
  std::uint64_t batch_id{0U};
  std::int64_t generated_at_ns{0};
  FrontierDecisionExportEvent event{FrontierDecisionExportEvent::NORMAL_SELECTION};
  FrontierDecisionExportOutcome outcome{
    FrontierDecisionExportOutcome::NO_CANDIDATES};
  bool suppression_filter_executed{true};
  bool suppression_enabled{false};
  bool suppression_runtime_active{false};
  std::size_t candidates_before_suppression{0U};
  std::size_t candidates_after_suppression{0U};
  int map_generation{0};
  int decision_map_generation{0};
  int costmap_generation{0};
  int local_costmap_generation{0};
  std::pair<int, int> robot_map_cell{0, 0};
  double search_min_goal_distance{0.0};
  geometry_msgs::msg::Pose robot_pose;
  std::string robot_pose_frame_id;
  std::int64_t robot_pose_timestamp_ns{0};
  std::string robot_pose_source;
  FrontierExportParameterSnapshot parameters;
  std::vector<FrontierDecisionCandidateObservation> candidates;
};

const char * to_string(FrontierDecisionExportEvent event) noexcept;
const char * to_string(FrontierDecisionExportOutcome outcome) noexcept;
std::uint64_t candidate_export_parameter_fingerprint(
  const FrontierExportParameterSnapshot & parameters);
}  // namespace frontier_exploration_ros2
