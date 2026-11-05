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

#include "frontier_exploration_ros2/frontier_candidate_export.hpp"

#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace frontier_exploration_ros2
{
namespace
{

std::string canonical_parameters(const FrontierExportParameterSnapshot & p)
{
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10)
         << p.schema_version << '|'
         << p.frontier_map_optimization_enabled << '|'
         << p.sigma_s << '|' << p.sigma_r << '|' << p.dilation_kernel_radius_cells << '|'
         << p.occ_threshold << '|' << p.min_frontier_size_cells << '|'
         << p.frontier_candidate_min_goal_distance_m << '|'
         << p.frontier_selection_min_distance << '|' << p.frontier_visit_tolerance << '|'
         << p.escape_enabled << '|' << p.sensor_effective_range_m << '|'
         << p.weight_distance_wd << '|' << p.weight_gain_ws << '|'
         << p.max_linear_speed_vmax << '|' << p.max_angular_speed_wmax << '|'
         << p.mrtsp_solver.size() << ':' << p.mrtsp_solver << '|'
         << p.dp_solver_candidate_limit << '|' << p.dp_planning_horizon << '|'
         << p.frontier_suppression_enabled << '|'
         << p.frontier_suppression_attempt_threshold << '|'
         << p.frontier_suppression_base_size_m << '|'
         << p.frontier_suppression_expansion_size_m << '|'
         << p.frontier_suppression_timeout_s << '|'
         << p.frontier_suppression_no_progress_timeout_s << '|'
         << p.frontier_suppression_progress_epsilon_m << '|'
         << p.frontier_suppression_startup_grace_period_s << '|'
         << p.frontier_suppression_max_attempt_records << '|'
         << p.frontier_suppression_max_regions << '|'
         << p.goal_preemption_enabled << '|' << p.goal_skip_on_blocked_goal << '|'
         << p.goal_preemption_min_interval_s << '|'
         << p.goal_preemption_lidar_range_m << '|'
         << p.goal_preemption_lidar_fov_deg << '|'
         << p.goal_preemption_lidar_ray_step_deg << '|'
         << p.goal_preemption_complete_if_within_m << '|'
         << p.goal_preemption_lidar_min_reveal_length_m << '|'
         << p.goal_preemption_lidar_yaw_offset_deg << '|'
         << p.global_frame.size() << ':' << p.global_frame << '|'
         << p.robot_base_frame.size() << ':' << p.robot_base_frame;
  return stream.str();
}

}  // namespace

const char * to_string(FrontierDecisionExportEvent event) noexcept
{
  switch (event) {
    case FrontierDecisionExportEvent::NORMAL_SELECTION: return "NORMAL_SELECTION";
    case FrontierDecisionExportEvent::ESCAPE_SELECTION: return "ESCAPE_SELECTION";
    case FrontierDecisionExportEvent::PREEMPTION_RESELECTION:
      return "PREEMPTION_RESELECTION";
    case FrontierDecisionExportEvent::SUPPRESSION_CLEARED_RESELECTION:
      return "SUPPRESSION_CLEARED_RESELECTION";
  }
  return "UNKNOWN";
}

const char * to_string(FrontierDecisionExportOutcome outcome) noexcept
{
  switch (outcome) {
    case FrontierDecisionExportOutcome::CANDIDATES_AVAILABLE:
      return "CANDIDATES_AVAILABLE";
    case FrontierDecisionExportOutcome::NO_CANDIDATES: return "NO_CANDIDATES";
    case FrontierDecisionExportOutcome::ALL_SUPPRESSED: return "ALL_SUPPRESSED";
  }
  return "UNKNOWN";
}

std::uint64_t candidate_export_parameter_fingerprint(
  const FrontierExportParameterSnapshot & parameters)
{
  constexpr std::uint64_t offset_basis = 14695981039346656037ULL;
  constexpr std::uint64_t prime = 1099511628211ULL;
  std::uint64_t hash = offset_basis;
  for (const unsigned char value : canonical_parameters(parameters)) {
    hash ^= value;
    hash *= prime;
  }
  return hash;
}

}  // namespace frontier_exploration_ros2
