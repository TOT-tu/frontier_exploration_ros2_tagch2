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

#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "frontier_exploration_ros2/frontier_candidate_export_ros.hpp"
#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{
namespace
{

class FakeGoalHandle : public GoalHandleInterface
{
public:
  void cancel_goal_async(
    std::function<void(bool, const std::string &)> callback) override
  {
    pending_callback = std::move(callback);
  }

  std::function<void(bool, const std::string &)> pending_callback;
};

geometry_msgs::msg::Pose pose(double x = 1.0, double y = 1.0)
{
  geometry_msgs::msg::Pose result;
  result.position.x = x;
  result.position.y = y;
  result.orientation.w = 1.0;
  return result;
}

nav_msgs::msg::OccupancyGrid grid(int value = 0)
{
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = "map";
  result.header.stamp.sec = 7;
  result.info.width = 20U;
  result.info.height = 20U;
  result.info.resolution = 1.0;
  result.info.origin.orientation.w = 1.0;
  result.data.assign(400U, static_cast<std::int8_t>(value));
  return result;
}

void set_cell(nav_msgs::msg::OccupancyGrid & map, int x, int y, int value)
{
  map.data[static_cast<std::size_t>(y) * map.info.width + static_cast<std::size_t>(x)] =
    static_cast<std::int8_t>(value);
}

FrontierCandidate candidate(
  double x, double y, int size = 8, bool goal_present = true)
{
  return FrontierCandidate{
    {x + 0.1, y + 0.2},
    {x, y},
    {static_cast<int>(x), static_cast<int>(y)},
    {static_cast<int>(x) - 1, static_cast<int>(y)},
    {x - 1.0, y},
    goal_present ? std::optional<std::pair<double, double>>{{x + 0.25, y + 0.5}} :
    std::nullopt,
    size,
    FrontierCandidate::CellBounds{1, 2, 3, 4},
    2.5};
}

struct RunResult
{
  std::vector<FrontierDecisionBatchObservation> observations;
  std::vector<GoalDispatchRequest> dispatches;
  int error_logs{0};
};

std::unique_ptr<FrontierExplorerCore> make_core(
  FrontierExplorerCoreParams parameters,
  RunResult & result,
  std::function<FrontierSearchResult(double)> search,
  bool throw_from_observer = false,
  bool configure_observer = true)
{
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return std::int64_t{7'000'000'123};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>{pose()};
    };
  callbacks.get_current_pose_metadata = []() {
      return std::optional<FrontierRobotPoseMetadata>{
        FrontierRobotPoseMetadata{"map", 6'500'000'000, "synthetic frozen TF"}};
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.dispatch_goal_request = [&result](const GoalDispatchRequest & request) {
      result.dispatches.push_back(request);
    };
  callbacks.frontier_search = [search = std::move(search)](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double min_goal_distance,
    bool)
    {
      return search(min_goal_distance);
    };
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_error = [&result](const std::string &) {result.error_logs += 1;};
  if (configure_observer) {
    callbacks.publish_candidate_batch = [&result, throw_from_observer](
      const FrontierDecisionBatchObservation & observation) {
        if (throw_from_observer) {
          throw std::runtime_error("synthetic export failure");
        }
        result.observations.push_back(observation);
      };
  }

  auto core = std::make_unique<FrontierExplorerCore>(parameters, callbacks);
  core->map = OccupancyGrid2d(grid());
  core->costmap = OccupancyGrid2d(grid());
  core->local_costmap = OccupancyGrid2d(grid());
  core->map_generation = 11;
  core->costmap_generation = 12;
  core->local_costmap_generation = 13;
  return core;
}

FrontierExplorerCoreParams export_parameters()
{
  FrontierExplorerCoreParams result;
  result.tag_ch2_candidate_export_enabled = true;
  result.tag_ch2_candidate_export_session_id = "synthetic-session";
  result.return_to_start_on_complete = false;
  result.frontier_candidate_min_goal_distance_m = 0.8;
  result.frontier_selection_min_distance = 0.0;
  return result;
}

void expect_same_dispatch(
  const GoalDispatchRequest & lhs, const GoalDispatchRequest & rhs)
{
  EXPECT_EQ(lhs.goal_kind, rhs.goal_kind);
  EXPECT_EQ(lhs.action_name, rhs.action_name);
  EXPECT_EQ(lhs.frontier_sequence.size(), rhs.frontier_sequence.size());
  EXPECT_DOUBLE_EQ(lhs.goal_pose.pose.position.x, rhs.goal_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(lhs.goal_pose.pose.position.y, rhs.goal_pose.pose.position.y);
}

}  // namespace

TEST(CandidateExportTests, NormalBatchPreservesFieldsVersionsPoseAndParameters)
{
  RunResult result;
  const auto first = candidate(4.0, 5.0, 17, true);
  const auto second = candidate(7.0, 8.0, 9, false);
  auto core = make_core(
    export_parameters(), result,
    [first, second](double) {
      return FrontierSearchResult{{first, second}, {1, 1}};
    });

  core->try_send_next_goal();

  ASSERT_EQ(result.observations.size(), 1U);
  const auto & batch = result.observations.front();
  EXPECT_EQ(batch.session_id, "synthetic-session");
  EXPECT_EQ(batch.batch_id, 1U);
  EXPECT_EQ(batch.event, FrontierDecisionExportEvent::NORMAL_SELECTION);
  EXPECT_EQ(batch.outcome, FrontierDecisionExportOutcome::CANDIDATES_AVAILABLE);
  EXPECT_TRUE(batch.suppression_filter_executed);
  EXPECT_FALSE(batch.suppression_enabled);
  EXPECT_FALSE(batch.suppression_runtime_active);
  EXPECT_EQ(batch.candidates_before_suppression, 2U);
  EXPECT_EQ(batch.candidates_after_suppression, 2U);
  EXPECT_EQ(batch.map_generation, 11);
  EXPECT_EQ(batch.decision_map_generation, 1);
  EXPECT_EQ(batch.costmap_generation, 12);
  EXPECT_EQ(batch.local_costmap_generation, 13);
  EXPECT_EQ(batch.robot_map_cell, std::make_pair(1, 1));
  EXPECT_DOUBLE_EQ(batch.search_min_goal_distance, 0.8);
  EXPECT_DOUBLE_EQ(batch.robot_pose.position.x, 1.0);
  EXPECT_EQ(batch.robot_pose_frame_id, "map");
  EXPECT_EQ(batch.robot_pose_timestamp_ns, 6'500'000'000);
  EXPECT_EQ(batch.robot_pose_source, "synthetic frozen TF");
  ASSERT_EQ(batch.candidates.size(), 2U);
  EXPECT_EQ(batch.candidates[0].source_index, 0U);
  EXPECT_EQ(batch.candidates[1].source_index, 1U);
  EXPECT_EQ(batch.candidates[0].pre_suppression_source_index, 0U);
  EXPECT_EQ(batch.candidates[1].pre_suppression_source_index, 1U);
  EXPECT_EQ(batch.candidates[0].candidate.goal_point, first.goal_point);
  EXPECT_FALSE(batch.candidates[1].candidate.goal_point.has_value());
  EXPECT_EQ(batch.candidates[0].candidate.visible_reveal_bounds->max_x, 3);
  EXPECT_DOUBLE_EQ(*batch.candidates[0].candidate.robot_center_distance_m, 2.5);
  EXPECT_EQ(batch.parameters.schema_version, kTagCh2FrontierParameterSchemaVersion);
  EXPECT_NE(batch.parameters.fingerprint_fnv1a64, 0U);
  EXPECT_EQ(
    batch.parameters.fingerprint_fnv1a64,
    candidate_export_parameter_fingerprint(batch.parameters));
  ASSERT_EQ(result.dispatches.size(), 1U);
}

TEST(CandidateExportTests, EmptyAndEscapeBatchesUseActualSnapshots)
{
  RunResult result;
  auto parameters = export_parameters();
  parameters.escape_enabled = true;
  auto core = make_core(
    parameters, result,
    [](double min_goal_distance) {
      FrontierSearchResult search;
      search.robot_map_cell = {1, 1};
      if (min_goal_distance == 0.0) {
        search.frontiers = {candidate(6.0, 6.0)};
      }
      return search;
    });

  core->try_send_next_goal();

  ASSERT_EQ(result.observations.size(), 2U);
  EXPECT_EQ(result.observations[0].event, FrontierDecisionExportEvent::NORMAL_SELECTION);
  EXPECT_EQ(result.observations[0].outcome, FrontierDecisionExportOutcome::NO_CANDIDATES);
  EXPECT_DOUBLE_EQ(result.observations[0].search_min_goal_distance, 0.8);
  EXPECT_EQ(result.observations[1].event, FrontierDecisionExportEvent::ESCAPE_SELECTION);
  EXPECT_EQ(
    result.observations[1].outcome,
    FrontierDecisionExportOutcome::CANDIDATES_AVAILABLE);
  EXPECT_DOUBLE_EQ(result.observations[1].search_min_goal_distance, 0.0);
  EXPECT_EQ(result.observations[1].batch_id, 2U);
  ASSERT_EQ(result.dispatches.size(), 1U);
}

TEST(CandidateExportTests, SuppressionReportsDisabledAndActiveFilteredStates)
{
  RunResult disabled;
  auto disabled_core = make_core(
    export_parameters(), disabled,
    [](double) {return FrontierSearchResult{{candidate(4.0, 4.0)}, {1, 1}};});
  disabled_core->try_send_next_goal();
  ASSERT_EQ(disabled.observations.size(), 1U);
  EXPECT_TRUE(disabled.observations[0].suppression_filter_executed);
  EXPECT_FALSE(disabled.observations[0].suppression_enabled);

  RunResult enabled;
  auto parameters = export_parameters();
  parameters.frontier_suppression_enabled = true;
  parameters.frontier_suppression_attempt_threshold = 1;
  parameters.frontier_suppression_startup_grace_period_s = 0.0;
  auto core = make_core(
    parameters, enabled,
    [](double) {return FrontierSearchResult{{candidate(4.0, 4.0)}, {1, 1}};});
  core->try_send_next_goal();
  ASSERT_EQ(enabled.dispatches.size(), 1U);
  core->goal_response_callback(core->current_dispatch_id, nullptr, false, "rejected");
  core->try_send_next_goal();

  ASSERT_EQ(enabled.observations.size(), 2U);
  EXPECT_TRUE(enabled.observations[0].suppression_enabled);
  EXPECT_TRUE(enabled.observations[0].suppression_runtime_active);
  EXPECT_EQ(enabled.observations[1].outcome, FrontierDecisionExportOutcome::ALL_SUPPRESSED);
  EXPECT_EQ(enabled.observations[1].candidates_before_suppression, 1U);
  EXPECT_EQ(enabled.observations[1].candidates_after_suppression, 0U);
  EXPECT_TRUE(enabled.observations[1].candidates.empty());
  EXPECT_EQ(enabled.dispatches.size(), 1U);

  FrontierSuppression suppression(FrontierSuppressionConfig{
    1, 1.0, 0.5, 90.0, 20.0, 0.1, 8, 8, 0.3});
  suppression.record_failed_attempt(candidate(4.0, 4.0), 1);
  std::vector<std::size_t> retained_indices;
  const auto retained = suppression.filter_frontiers(
    FrontierSequence{candidate(4.0, 4.0), candidate(8.0, 8.0)},
    &retained_indices);
  ASSERT_EQ(retained.size(), 1U);
  ASSERT_EQ(retained_indices.size(), 1U);
  EXPECT_EQ(retained_indices[0], 1U);
  EXPECT_DOUBLE_EQ(retained[0].center_point.first, 8.0);

  RunResult partially_filtered;
  auto partial_core = make_core(
    parameters, partially_filtered,
    [](double) {
      return FrontierSearchResult{
        {candidate(4.0, 4.0), candidate(8.0, 8.0)}, {1, 1}};
    });
  partial_core->try_send_next_goal();
  ASSERT_EQ(partially_filtered.dispatches.size(), 1U);
  partial_core->goal_response_callback(
    partial_core->current_dispatch_id, nullptr, false, "rejected");
  partial_core->try_send_next_goal();
  ASSERT_EQ(partially_filtered.observations.size(), 2U);
  const auto & partial = partially_filtered.observations.back();
  ASSERT_EQ(partial.candidates.size(), 1U);
  EXPECT_EQ(partial.candidates[0].source_index, 0U);
  EXPECT_EQ(partial.candidates[0].pre_suppression_source_index, 1U);
  EXPECT_DOUBLE_EQ(partial.candidates[0].candidate.center_point.first, 8.0);
}

TEST(CandidateExportTests, ReselectionEntrypointsUseTheirCurrentCandidateSets)
{
  bool replacement = false;
  RunResult preemption;
  auto parameters = export_parameters();
  parameters.goal_skip_on_blocked_goal = true;
  auto core = make_core(
    parameters, preemption,
    [&replacement](double) {
      return FrontierSearchResult{{replacement ? candidate(8.0, 8.0) : candidate(4.0, 4.0)},
        {1, 1}};
    });
  core->try_send_next_goal();
  ASSERT_EQ(preemption.dispatches.size(), 1U);
  core->goal_response_callback(
    core->current_dispatch_id, std::make_shared<FakeGoalHandle>(), true, "");
  auto blocked_costmap = grid();
  set_cell(blocked_costmap, 4, 4, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);
  core->costmap_generation += 1;
  core->frontier_snapshot.reset();
  replacement = true;
  core->consider_preempt_active_goal("map");

  ASSERT_GE(preemption.observations.size(), 2U);
  const auto & reselection = preemption.observations.back();
  EXPECT_EQ(
    reselection.event, FrontierDecisionExportEvent::PREEMPTION_RESELECTION);
  ASSERT_EQ(reselection.candidates.size(), 1U);
  EXPECT_DOUBLE_EQ(reselection.candidates[0].candidate.center_point.first, 8.0);
  EXPECT_EQ(reselection.costmap_generation, 13);

  RunResult suppression_cleared;
  auto clear_core = make_core(
    export_parameters(), suppression_cleared,
    [](double) {return FrontierSearchResult{{candidate(9.0, 9.0)}, {1, 1}};});
  clear_core->goal_in_progress = true;
  clear_core->active_goal_kind = "suppressed_return_to_start";
  clear_core->consider_cancel_suppressed_return_to_start();
  ASSERT_EQ(suppression_cleared.observations.size(), 1U);
  EXPECT_EQ(
    suppression_cleared.observations[0].event,
    FrontierDecisionExportEvent::SUPPRESSION_CLEARED_RESELECTION);
  ASSERT_EQ(suppression_cleared.observations[0].candidates.size(), 1U);
  EXPECT_DOUBLE_EQ(
    suppression_cleared.observations[0].candidates[0].candidate.center_point.first, 9.0);
}

TEST(CandidateExportTests, DisabledMissingAndThrowingObserversDoNotChangeDecisions)
{
  const auto search = [](double) {
      return FrontierSearchResult{{candidate(5.0, 5.0), candidate(7.0, 7.0)}, {1, 1}};
    };
  RunResult disabled;
  auto disabled_parameters = export_parameters();
  disabled_parameters.tag_ch2_candidate_export_enabled = false;
  auto disabled_core = make_core(disabled_parameters, disabled, search);
  disabled_core->try_send_next_goal();

  RunResult enabled;
  auto enabled_core = make_core(export_parameters(), enabled, search);
  enabled_core->try_send_next_goal();

  RunResult throwing;
  auto throwing_core = make_core(export_parameters(), throwing, search, true);
  throwing_core->try_send_next_goal();

  RunResult missing;
  auto missing_core = make_core(export_parameters(), missing, search, false, false);
  missing_core->try_send_next_goal();

  ASSERT_EQ(disabled.dispatches.size(), 1U);
  ASSERT_EQ(enabled.dispatches.size(), 1U);
  ASSERT_EQ(throwing.dispatches.size(), 1U);
  ASSERT_EQ(missing.dispatches.size(), 1U);
  expect_same_dispatch(disabled.dispatches[0], enabled.dispatches[0]);
  expect_same_dispatch(disabled.dispatches[0], throwing.dispatches[0]);
  expect_same_dispatch(disabled.dispatches[0], missing.dispatches[0]);
  EXPECT_TRUE(disabled.observations.empty());
  EXPECT_EQ(enabled.observations.size(), 1U);
  EXPECT_EQ(throwing.error_logs, 1);
  EXPECT_TRUE(missing.observations.empty());
  EXPECT_EQ(disabled_core->suppressed_region_count(), enabled_core->suppressed_region_count());
  EXPECT_EQ(disabled_core->goal_state, enabled_core->goal_state);
}

TEST(CandidateExportTests, DuplicateSourceIndicesAndRosSerializationPreserveOptionalFields)
{
  const FrontierCandidate duplicate = candidate(3.0, 3.0);
  RunResult duplicate_result;
  auto duplicate_core = make_core(
    export_parameters(), duplicate_result,
    [duplicate](double) {
      return FrontierSearchResult{{duplicate, duplicate}, {1, 1}};
    });
  duplicate_core->try_send_next_goal();
  ASSERT_EQ(duplicate_result.observations.size(), 1U);
  ASSERT_EQ(duplicate_result.observations[0].candidates.size(), 2U);
  EXPECT_EQ(duplicate_result.observations[0].candidates[0].source_index, 0U);
  EXPECT_EQ(duplicate_result.observations[0].candidates[1].source_index, 1U);
  EXPECT_EQ(
    duplicate_result.observations[0].candidates[0].pre_suppression_source_index, 0U);
  EXPECT_EQ(
    duplicate_result.observations[0].candidates[1].pre_suppression_source_index, 1U);

  FrontierDecisionBatchObservation observation;
  observation.session_id = "serialization-session";
  observation.batch_id = 42U;
  observation.generated_at_ns = -1;
  observation.event = FrontierDecisionExportEvent::ESCAPE_SELECTION;
  observation.outcome = FrontierDecisionExportOutcome::CANDIDATES_AVAILABLE;
  observation.robot_pose_frame_id = "map";
  observation.robot_pose_timestamp_ns = -2;
  observation.parameters.schema_version = kTagCh2FrontierParameterSchemaVersion;
  observation.parameters.global_frame = "map";
  observation.parameters.robot_base_frame = "base_footprint";
  observation.parameters.fingerprint_fnv1a64 =
    candidate_export_parameter_fingerprint(observation.parameters);
  observation.candidates = {
    {0U, 2U, candidate(3.0, 3.0, 4, true)},
    {1U, 4U, candidate(6.0, 6.0, 5, false)}};

  const auto message = to_ros_message(observation, "0123456789abcdef");
  EXPECT_EQ(message.header.stamp.sec, 0);
  EXPECT_EQ(message.robot_pose_stamp.sec, 0);
  EXPECT_TRUE(message.candidates[0].has_goal_point);
  EXPECT_FALSE(message.candidates[1].has_goal_point);
  EXPECT_TRUE(message.candidates[0].has_visible_reveal_bounds);
  EXPECT_TRUE(message.candidates[0].has_robot_center_distance_m);

  rclcpp::Serialization<msg::TagCh2FrontierBatch> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&message, &serialized);
  msg::TagCh2FrontierBatch restored;
  serializer.deserialize_message(&serialized, &restored);
  EXPECT_EQ(restored.session_id, observation.session_id);
  EXPECT_EQ(restored.batch_id, 42U);
  ASSERT_EQ(restored.candidates.size(), 2U);
  EXPECT_EQ(restored.candidates[0].source_index, 0U);
  EXPECT_EQ(restored.candidates[1].source_index, 1U);
  EXPECT_EQ(restored.candidates[0].pre_suppression_source_index, 2U);
  EXPECT_EQ(restored.candidates[1].pre_suppression_source_index, 4U);
  EXPECT_FALSE(restored.candidates[1].has_goal_point);
  EXPECT_EQ(restored.parameters.fingerprint_fnv1a64,
    observation.parameters.fingerprint_fnv1a64);
}

TEST(CandidateExportTests, LargeBatchRemainsSerializable)
{
  FrontierDecisionBatchObservation observation;
  observation.session_id = "large-batch";
  observation.batch_id = 77U;
  observation.generated_at_ns = 10;
  observation.robot_pose_timestamp_ns = 10;
  observation.robot_pose_frame_id = "map";
  observation.parameters.global_frame = "map";
  observation.parameters.robot_base_frame = "base_footprint";
  observation.parameters.fingerprint_fnv1a64 =
    candidate_export_parameter_fingerprint(observation.parameters);
  constexpr std::size_t candidate_count = 2048U;
  observation.candidates.reserve(candidate_count);
  for (std::size_t index = 0U; index < candidate_count; ++index) {
    observation.candidates.push_back({
      index,
      index,
      candidate(
        static_cast<double>(index % 20U),
        static_cast<double>((index / 20U) % 20U),
        static_cast<int>(index + 1U),
        index % 2U == 0U)});
  }
  observation.candidates_before_suppression = candidate_count;
  observation.candidates_after_suppression = candidate_count;

  const auto message = to_ros_message(observation, "large-source-revision");
  ASSERT_EQ(message.candidates.size(), candidate_count);
  rclcpp::Serialization<msg::TagCh2FrontierBatch> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&message, &serialized);
  msg::TagCh2FrontierBatch restored;
  serializer.deserialize_message(&serialized, &restored);
  ASSERT_EQ(restored.candidates.size(), candidate_count);
  EXPECT_EQ(restored.candidates.back().source_index, candidate_count - 1U);
  EXPECT_EQ(restored.candidates.back().size, static_cast<int>(candidate_count));
}

}  // namespace frontier_exploration_ros2
