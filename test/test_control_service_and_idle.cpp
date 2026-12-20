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

#include <gtest/gtest.h>

#include <action_msgs/msg/goal_status.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/string.hpp>

#include <filesystem>
#include <fstream>
#include <chrono>
#include <algorithm>
#include <iomanip>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "frontier_exploration_ros2/frontier_explorer_node.hpp"
#include "frontier_exploration_ros2/srv/control_exploration.hpp"
#include "frontier_exploration_ctl_detail.hpp"

namespace frontier_exploration_ros2
{

class FrontierExplorerNodeTestAccess
{
public:
  static void check_grid_time(FrontierExplorerNode & node)
  {
    auto & core = *node.core_;
    auto now = node.get_clock()->now();
    auto stamp = now - rclcpp::Duration::from_seconds(0.2);
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp;
    grid.header.frame_id = "map";
    grid.info.width = grid.info.height = 10;
    grid.info.resolution = 1;
    grid.info.origin.orientation.w = 1;
    grid.data.assign(100, 0);
    core.costmap = OccupancyGrid2d(grid);
    grid.header.frame_id = "odom";
    grid.data[21] = 97;
    core.local_costmap = OccupancyGrid2d(grid);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.header.stamp = stamp;
    tf.transform.translation.x = 1;
    tf.transform.rotation.w = 1;
    ASSERT_TRUE(node.tf_buffer_->setTransform(tf, "fixture"));
    tf.header.stamp = now;
    tf.transform.translation.x = 0;
    ASSERT_TRUE(node.tf_buffer_->setTransform(tf, "fixture"));
    const auto blocked = core.endpoint_cost_status({2.5, 2.5}, "test");
    ASSERT_TRUE(blocked);
    EXPECT_NE(blocked->find("cost=97"), std::string::npos);
    grid.header.stamp = now;
    core.local_costmap = OccupancyGrid2d(grid);
    EXPECT_FALSE(core.endpoint_cost_status({2.5, 2.5}, "test"));
    grid.header.frame_id = "missing";
    core.local_costmap = OccupancyGrid2d(grid);
    EXPECT_EQ(core.endpoint_cost_status({2.5, 2.5}, "test"), "LOCAL_TF_UNAVAILABLE");
  }

  static void arm_tag_ch2_decision(
    FrontierExplorerNode & node,
    const msg::TagCh2FrontierBatch & batch,
    std::uint64_t decision_id,
    const FrontierLike & frontier)
  {
    node.latest_tag_ch2_batch_ = batch;
    node.latest_tag_ch2_source_indices_ = {7U};
    node.core_->exploration_enabled = true;
    node.core_->tag_ch2_waiting_decision_ = true;
    node.core_->tag_ch2_active_decision_id_ = decision_id;
    auto armed_frontier = frontier;
    if (!batch.candidates.empty() && armed_frontier.center_cell == std::make_pair(0, 0)) {
      armed_frontier.center_cell = {
        batch.candidates.front().center_cell_x,
        batch.candidates.front().center_cell_y};
    }
    node.core_->tag_ch2_pending_frontier_sequence_ = {armed_frontier};
    geometry_msgs::msg::Pose request_pose;
    request_pose.orientation.w = 1.0;
    node.core_->tag_ch2_pending_robot_pose_ = request_pose;
    nav_msgs::msg::OccupancyGrid map_msg;
    map_msg.header.frame_id = "map";
    map_msg.header.stamp = node.get_clock()->now();
    map_msg.info.width = 10U;
    map_msg.info.height = 10U;
    map_msg.info.resolution = 1.0;
    map_msg.info.origin.orientation.w = 1.0;
    map_msg.data.assign(100U, 0);
    node.core_->map = OccupancyGrid2d(map_msg);
    node.core_->decision_map = OccupancyGrid2d(map_msg);
    node.core_->costmap = OccupancyGrid2d(map_msg);
    node.core_->local_costmap = OccupancyGrid2d(map_msg);
    node.core_->tag_ch2_navigation_opportunity_id_ = 9U;
    node.core_->tag_ch2_decision_attempt_count_ = 1U;
    node.core_->tag_ch2_navigation_opportunity_active_ = true;
  }

  static void receive(
    FrontierExplorerNode & node,
    const msg::TagCh2DecisionResult & result)
  {
    node.receiveTagCh2DecisionResult(
      std::make_shared<const msg::TagCh2DecisionResult>(result));
  }

  static bool request_decision(
    FrontierExplorerNode & node,
    std::uint64_t decision_id,
    const geometry_msgs::msg::Pose & pose,
    const FrontierSequence & sequence)
  {
    return node.requestTagCh2Decision(decision_id, pose, sequence);
  }

  static bool recovery_waiting(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_recovery_waiting_;
  }

  static bool exploration_enabled(const FrontierExplorerNode & node)
  {
    return node.core_->exploration_enabled;
  }

  static bool waiting_decision(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_waiting_decision();
  }

  static int current_dispatch_id(const FrontierExplorerNode & node)
  {
    return node.core_->current_dispatch_id;
  }

  static bool goal_in_progress(const FrontierExplorerNode & node)
  {
    return node.core_->goal_in_progress;
  }

  static void request_baseline_fallback(FrontierExplorerNode & node)
  {
    node.core_->request_tag_ch2_baseline_fallback();
  }

  static bool baseline_fallback_available(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_baseline_fallback_available();
  }

  static bool baseline_fallback_pending(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_baseline_fallback_pending();
  }

  static std::size_t input_refresh_failure_count(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_input_refresh_failure_count();
  }

  static std::size_t nonrefresh_failure_count(const FrontierExplorerNode & node)
  {
    return node.core_->tag_ch2_recovery_failure_count();
  }

  static std::string goal_uuid(const FrontierExplorerNode & node, int dispatch_id)
  {
    const auto found = node.navigate_goal_uuid_by_dispatch_.find(dispatch_id);
    return found == node.navigate_goal_uuid_by_dispatch_.end() ? "" : found->second;
  }

  static void deliver_late_result(FrontierExplorerNode & node, int dispatch_id)
  {
    node.core_->get_result_callback(
      dispatch_id,
      action_msgs::msg::GoalStatus::STATUS_ABORTED,
      1,
      "late result");
  }

  static void emit_ours_boundary(FrontierExplorerNode & node) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id="map"; grid.header.stamp.sec=10;
    grid.info.width=2; grid.info.height=2; grid.info.resolution=0.1;
    grid.info.origin.orientation.w=1; grid.data={-1,0,100,0};
    node.core_->map=OccupancyGrid2d(grid);
    node.core_->callbacks.on_endgame_evaluation("{\"map_stamp_ns\":10000000000}");
    node.core_->callbacks.on_endgame_progress_reset(
      "{\"reason\":\"MAP_ORIGIN_NON_CELL_SHIFT\",\"map_generation\":1}", grid);
    node.core_->callbacks.on_endgame_progress_observation(
      "{\"schema\":\"tag_ch2_world_progress_observation_v1\",\"map_generation\":2}");
    node.core_->callbacks.on_ours_satisficing_stop();
  }

  static void trigger_exploration_complete(FrontierExplorerNode & node)
  {
    node.core_->handle_exploration_complete(geometry_msgs::msg::Pose{});
  }
};

namespace
{

using ControlExploration = frontier_exploration_ros2::srv::ControlExploration;

class FakeGoalHandle : public GoalHandleInterface
{
public:
  void cancel_goal_async(
    std::function<void(bool accepted, const std::string & error_message)> callback) override
  {
    cancel_calls += 1;
    pending_callback = std::move(callback);
  }

  void resolve_cancel(bool accepted = true, const std::string & error_message = "")
  {
    if (pending_callback) {
      pending_callback(accepted, error_message);
      pending_callback = nullptr;
    }
  }

  int cancel_calls{0};

private:
  std::function<void(bool accepted, const std::string & error_message)> pending_callback;
};

geometry_msgs::msg::Pose make_pose(double x = 0.0, double y = 0.0)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.w = 1.0;
  return pose;
}

FrontierCandidate make_frontier(double x, double y, int size = 1)
{
  return FrontierCandidate{{x, y}, {x, y}, size};
}

nav_msgs::msg::OccupancyGrid build_grid(int width, int height, int default_value)
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.info.width = static_cast<uint32_t>(width);
  msg.info.height = static_cast<uint32_t>(height);
  msg.info.resolution = 1.0;
  msg.info.origin.orientation.w = 1.0;
  msg.data.assign(static_cast<std::size_t>(width * height), static_cast<int8_t>(default_value));
  return msg;
}

msg::TagCh2FrontierBatch make_tag_ch2_batch()
{
  msg::TagCh2FrontierBatch batch;
  batch.header.frame_id = "map";
  batch.session_id = "test-session";
  batch.batch_id = 42U;
  msg::TagCh2FrontierCandidate candidate;
  candidate.source_index = 7U;
  candidate.center_cell_x = 2;
  candidate.center_cell_y = 3;
  candidate.has_goal_point = true;
  candidate.goal_point.x = 2.0;
  candidate.goal_point.y = 3.0;
  batch.candidates.push_back(candidate);
  return batch;
}

msg::TagCh2DecisionResult make_tag_ch2_result(
  std::uint8_t status,
  bool cleanup_confirmed,
  std::uint64_t decision_id = 11U)
{
  msg::TagCh2DecisionResult result;
  result.session_id = "test-session";
  result.batch_id = 42U;
  result.decision_id = decision_id;
  result.status = status;
  if (status == msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED) {
    result.full_plancost_status = msg::TagCh2DecisionResult::FULL_STATUS_DECISION_SELECTED;
  } else if (status == msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED) {
    result.full_plancost_status = msg::TagCh2DecisionResult::FULL_STATUS_MAP_REBUILD_REQUIRED;
  } else {
    result.full_plancost_status = msg::TagCh2DecisionResult::FULL_STATUS_PARTIAL_MATRIX_UNUSABLE;
  }
  result.reason = "test";
  result.selected_source_index = 7U;
  result.selected_sequence_index = 0U;
  result.selected_goal.header.frame_id = "map";
  result.selected_goal.pose = make_pose(2.0, 3.0);
  result.query_cleanup_confirmed = cleanup_confirmed;
  return result;
}

TEST(ControlCoreSessionTests, StopExplorationSessionDisablesScheduling)
{
  int frontier_search_calls = 0;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.frontier_search =
    [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      return FrontierSearchResult{};
    };

  FrontierExplorerCore core(FrontierExplorerCoreParams{}, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.stop_exploration_session("test stop");
  core.try_send_next_goal();

  EXPECT_EQ(frontier_search_calls, 0);
}

TEST(ControlCoreSessionTests, StopExplorationSessionEmitsStructuredRecoveryEventBeforeReset)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_candidate_export_session_id = "stop-event-session";
  params.tag_ch2_candidate_export_enabled = true;
  params.tag_ch2_run_id = "stop-event-run";
  std::vector<std::string> warnings;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.steady_now_ns = []() {return int64_t{123456789};};
  callbacks.log_warn = [&warnings](const std::string & message) {warnings.push_back(message);};

  FrontierExplorerCore core(params, callbacks);
  core.stop_exploration_session("EXPLORATION_RECOVERY_EXHAUSTED:INPUT_REFRESH_COUNT_LIMIT");

  const auto found = std::find_if(
    warnings.begin(), warnings.end(), [](const std::string & message) {
      return message.find("EXPLORATION_SESSION_STOP_REQUESTED") != std::string::npos;
    });
  ASSERT_NE(found, warnings.end());
  EXPECT_NE(found->find("event_name=EXPLORATION_SESSION_STOP_REQUESTED"), std::string::npos);
  EXPECT_NE(found->find("reason_category=RECOVERY_BUDGET_EXHAUSTED"), std::string::npos);
  EXPECT_NE(found->find("run_id=\"stop-event-run\""), std::string::npos);
  EXPECT_NE(found->find("session_id=\"stop-event-session\""), std::string::npos);
  EXPECT_NE(found->find("monotonic_timestamp_ns=123456789"), std::string::npos);
  EXPECT_NE(found->find("input_refresh_failure_count=0"), std::string::npos);
  // Export the producer's exact structured event for the deterministic
  // cross-module Analyzer/Monitor chain test; this is not runtime behavior.
  std::cout << *found << '\n';
  EXPECT_FALSE(core.exploration_enabled);
}

TEST(ControlCoreSessionTests, StopReasonClassificationUsesProductionReasons)
{
  const std::vector<std::pair<std::string, std::string>> cases{
    {"Stopping exploration", "USER_OR_CONTROL_STOP"},
    {"Stopping exploration and shutting down the node", "USER_OR_CONTROL_STOP"},
    {"Stopping exploration and preparing node shutdown", "USER_OR_CONTROL_STOP"},
    {"USER_STOP", "USER_OR_CONTROL_STOP"},
    {"CONTROL_STOP", "USER_OR_CONTROL_STOP"},
    {"Frontier exploration initialized in cold idle mode", "INITIALIZATION"},
    {"EXPLORATION_RECOVERY_EXHAUSTED:INPUT_REFRESH_COUNT_LIMIT", "RECOVERY_BUDGET_EXHAUSTED"},
    {"EXPLORATION_RECOVERY_EXHAUSTED:INPUT_REFRESH_WALL_TIME_LIMIT", "RECOVERY_BUDGET_EXHAUSTED"},
    {"EXPLORATION_RECOVERY_EXHAUSTED:NONREFRESH_FAILURE_LIMIT", "RECOVERY_BUDGET_EXHAUSTED"},
    {"SAFETY_BLOCKED_QUERY_CLEANUP_UNCONFIRMED", "SAFETY_BLOCKED"},
    {"ACTION_SUBMISSION_UNCERTAIN", "ACTION_SUBMISSION_UNCERTAIN"},
    {"BASELINE_FALLBACK_FAILED", "BASELINE_FALLBACK_FAILURE"},
    {"unknown stop reason", "OTHER_STOP"},
  };
  FrontierExplorerCoreParams params;
  params.tag_ch2_run_id = "classification-run";
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.steady_now_ns = []() {return int64_t{123456789};};
  std::vector<std::string> warnings;
  callbacks.log_warn = [&warnings](const std::string & message) {warnings.push_back(message);};
  FrontierExplorerCore core(params, callbacks);
  for (const auto & item : cases) {
    core.stop_exploration_session(item.first);
    ASSERT_FALSE(warnings.empty());
    EXPECT_NE(warnings.back().find("reason_category=" + item.second), std::string::npos)
      << item.first;
  }
}

TEST(ControlCoreSessionTests, TagCh2DecisionSuspendsOriginalDispatchAndAcceptsBoundResult)
{
  int request_calls = 0;
  int dispatch_calls = 0;
  FrontierSequence requested;
  GoalDispatchRequest dispatched;
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = "tag_ch2_refinement";
  params.tag_ch2_candidate_export_enabled = true;
  params.tag_ch2_candidate_export_session_id = "session-refresh";
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));};
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.frontier_search = [](const geometry_msgs::msg::Pose &, const OccupancyGrid2d &,
    const OccupancyGrid2d &, const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.robot_map_cell = {1, 1};
      result.frontiers = {make_frontier(2.0, 2.0, 10), make_frontier(3.0, 3.0, 8)};
      return result;
    };
  callbacks.request_tag_ch2_decision = [&request_calls, &requested](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence & sequence) {
      request_calls += 1; requested = sequence; return true;
    };
  callbacks.dispatch_goal_request = [&dispatch_calls, &dispatched](const GoalDispatchRequest & request) {
      dispatch_calls += 1; dispatched = request;
    };
  FrontierExplorerCore core(params, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.try_send_next_goal();
  EXPECT_EQ(request_calls, 1);
  EXPECT_EQ(dispatch_calls, 0);
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  ASSERT_FALSE(requested.empty());
  geometry_msgs::msg::PoseStamped selected;
  selected.header.frame_id = "map";
  selected.pose = make_pose(4.0, 4.0);
  ASSERT_TRUE(core.accept_tag_ch2_decision(
    1, 0, selected, "ONLINE_SELECTED", "test", "session-1", 7, 3));
  EXPECT_FALSE(core.tag_ch2_waiting_decision());
  EXPECT_EQ(dispatch_calls, 1);
  EXPECT_EQ(dispatched.goal_kind, "tag_ch2_refinement");
  EXPECT_TRUE(dispatched.tag_ch2_decision);
  EXPECT_EQ(dispatched.tag_ch2_session_id, "session-1");
  EXPECT_EQ(dispatched.tag_ch2_batch_id, 7U);
  EXPECT_EQ(dispatched.tag_ch2_decision_id, 1U);
  EXPECT_EQ(dispatched.tag_ch2_selected_sequence_index, 0U);
  EXPECT_EQ(dispatched.tag_ch2_selected_source_index, 3U);
  EXPECT_GT(dispatched.tag_ch2_navigation_opportunity_id, 0U);
  EXPECT_EQ(dispatched.tag_ch2_decision_attempt_index, 1U);
  // The result Pose is only a frozen endpoint echo.  Explorer reconstructs
  // the final navigation pose from the selected frontier identity.
  EXPECT_DOUBLE_EQ(dispatched.goal_pose.pose.position.x, 2.0);
}

TEST(ControlCoreSessionTests, InputRefreshReentersCandidateBatchAndDispatchesNewDecision)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = "tag_ch2_refinement";
  params.tag_ch2_candidate_export_enabled = true;
  params.tag_ch2_candidate_export_session_id = "session-refresh";
  params.post_goal_settle_enabled = false;
  std::size_t search_calls = 0U;
  std::size_t request_calls = 0U;
  std::vector<FrontierDecisionBatchObservation> batches;
  std::vector<GoalDispatchRequest> dispatches;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.frontier_search = [&search_calls](
    const geometry_msgs::msg::Pose &, const OccupancyGrid2d &, const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &, double, bool) {
      ++search_calls;
      FrontierSearchResult result;
      result.robot_map_cell = {1, 1};
      result.frontiers = {make_frontier(
          search_calls == 1U ? 2.0 : 3.0, search_calls == 1U ? 2.0 : 3.0, 10)};
      return result;
    };
  callbacks.publish_candidate_batch = [&batches](const FrontierDecisionBatchObservation & observation) {
      batches.push_back(observation);
    };
  callbacks.request_tag_ch2_decision = [&request_calls](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++request_calls;
      return true;
    };
  callbacks.dispatch_goal_request = [&dispatches](const GoalDispatchRequest & request) {
      dispatches.push_back(request);
    };
  FrontierExplorerCore core(params, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.try_send_next_goal();
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  const auto first_batch_count = batches.size();
  ASSERT_EQ(request_calls, 1U);
  geometry_msgs::msg::PoseStamped selected;
  selected.header.frame_id = "map";
  selected.pose = make_pose(2.0, 2.0);
  ASSERT_TRUE(core.accept_tag_ch2_decision(
    1U, 0U, selected, "ONLINE_SELECTED", "decision-1", "session-refresh", 1U, 0U));
  ASSERT_EQ(dispatches.size(), 1U);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core.goal_response_callback(core.current_dispatch_id, fake_handle, true, "");
  core.get_result_callback(
    core.current_dispatch_id, action_msgs::msg::GoalStatus::STATUS_CANCELED, 0, "preemption");
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  ASSERT_EQ(request_calls, 2U);
  ASSERT_GT(batches.size(), first_batch_count);
  ASSERT_NE(batches.front().batch_id, batches.back().batch_id);
  ASSERT_EQ(batches.front().session_id, batches.back().session_id);
  selected.pose = make_pose(3.0, 3.0);
  ASSERT_TRUE(core.accept_tag_ch2_decision(
    2U, 0U, selected, "ONLINE_SELECTED", "decision-2", "session-refresh", 2U, 0U));
  ASSERT_EQ(dispatches.size(), 2U);
  EXPECT_EQ(dispatches.back().goal_kind, "tag_ch2_refinement");
  EXPECT_EQ(dispatches.back().tag_ch2_decision_id, 2U);
  EXPECT_NE(dispatches.front().tag_ch2_batch_id, dispatches.back().tag_ch2_batch_id);
  ASSERT_TRUE(dispatches.front().frontier.has_value() && dispatches.back().frontier.has_value());
  // Candidate geometry may legitimately be unchanged; the qualification is
  // the new Batch/Decision identity and a second pass through dispatch.
}

TEST(ControlCoreSessionTests, TagCh2CancelInvalidatesPendingDecision)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = "tag_ch2_refinement";
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));};
  callbacks.frontier_search = [](const geometry_msgs::msg::Pose &, const OccupancyGrid2d &,
    const OccupancyGrid2d &, const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result; result.frontiers = {make_frontier(2.0, 2.0, 10)}; return result;
    };
  callbacks.request_tag_ch2_decision = [](std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      return true;
    };
  FrontierExplorerCore core(params, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.try_send_next_goal();
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  core.cancel_tag_ch2_decision("stop");
  EXPECT_FALSE(core.tag_ch2_waiting_decision());
  geometry_msgs::msg::PoseStamped selected;
  EXPECT_FALSE(core.accept_tag_ch2_decision(1, 0, selected, "ONLINE_SELECTED", "late"));
}

TEST(ControlCoreSessionTests, TagCh2UncertainActionSubmissionStopsWithoutNewDecision)
{
  int request_calls = 0;
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = "tag_ch2_refinement";
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));};
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.frontier_search = [](const geometry_msgs::msg::Pose &, const OccupancyGrid2d &,
    const OccupancyGrid2d &, const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.frontiers = {make_frontier(2.0, 2.0, 10)};
      return result;
    };
  callbacks.request_tag_ch2_decision = [&request_calls](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++request_calls; return true;
    };
  callbacks.dispatch_goal_request = [](const GoalDispatchRequest &) {};
  FrontierExplorerCore core(params, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.try_send_next_goal();
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  geometry_msgs::msg::PoseStamped selected;
  selected.header.frame_id = "map";
  selected.pose = make_pose(2.0, 2.0);
  ASSERT_TRUE(core.accept_tag_ch2_decision(1, 0, selected, "ONLINE_SELECTED", "test", "s", 1, 0));
  EXPECT_EQ(core.current_dispatch_id, 1);
  EXPECT_EQ(core.active_goal_kind, "tag_ch2_refinement");
  const int requests_before_uncertain = request_calls;
  core.goal_response_callback(
    core.current_dispatch_id, nullptr, false, "SUBMISSION_UNCERTAIN: transport threw");
  EXPECT_FALSE(core.exploration_enabled);
  EXPECT_EQ(request_calls, requests_before_uncertain);
}

TEST(ControlCoreSessionTests, TagCh2BoundedRedecisionDoesNotResetAcrossBatchChanges)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = "tag_ch2_refinement";
  int request_calls = 0;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.frontier_search = [](const geometry_msgs::msg::Pose &, const OccupancyGrid2d &,
    const OccupancyGrid2d &, const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.robot_map_cell = {1, 1};
      result.frontiers = {make_frontier(2.0, 2.0, 10)};
      return result;
    };
  callbacks.request_tag_ch2_decision =
    [&request_calls](std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++request_calls;
      return true;
    };
  FrontierExplorerCore core(params, callbacks);
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));

  core.try_send_next_goal();
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  core.cancel_tag_ch2_decision("first invalid decision");
  core.try_send_next_goal();
  ASSERT_TRUE(core.tag_ch2_waiting_decision());
  core.cancel_tag_ch2_decision("second invalid decision");
  // Decision attempts are audit identities; normal replacement decisions are
  // not blocked merely because the opportunity has accumulated attempts.
  core.try_send_next_goal();
  EXPECT_EQ(request_calls, 3);
  EXPECT_TRUE(core.tag_ch2_waiting_decision());
  core.cancel_tag_ch2_decision("third invalid decision");
  core.try_send_next_goal();
  EXPECT_EQ(request_calls, 4);
  EXPECT_TRUE(core.tag_ch2_waiting_decision());
  core.cancel_tag_ch2_decision("fourth invalid decision");
  core.try_send_next_goal();
  EXPECT_EQ(request_calls, 5);
  EXPECT_TRUE(core.exploration_enabled);
  EXPECT_TRUE(core.tag_ch2_waiting_decision());
}

TEST(ControlCoreSessionTests, InputRefreshFailureCounterIsSeparateFromDecisionAttempts)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_input_refresh_max_consecutive_failures = 6U;
  params.tag_ch2_input_refresh_max_wall_time_s = 8.0;
  int64_t steady_now = 1'000'000'000;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.steady_now_ns = [&steady_now]() {return steady_now;};
  FrontierExplorerCore core(params, callbacks);
  EXPECT_EQ(core.tag_ch2_input_refresh_failure_count(), 0U);
  core.record_tag_ch2_input_refresh_failure();
  core.record_tag_ch2_input_refresh_failure();
  EXPECT_EQ(core.tag_ch2_input_refresh_failure_count(), 2U);
  EXPECT_FALSE(core.tag_ch2_input_refresh_budget_exhausted());
  core.record_tag_ch2_input_refresh_failure();
  core.record_tag_ch2_input_refresh_failure();
  core.record_tag_ch2_input_refresh_failure();
  core.record_tag_ch2_input_refresh_failure();
  std::string reason;
  EXPECT_TRUE(core.tag_ch2_input_refresh_budget_exhausted(&reason));
  EXPECT_EQ(reason, "INPUT_REFRESH_COUNT_LIMIT");

  FrontierExplorerCoreCallbacks time_callbacks;
  time_callbacks.steady_now_ns = [&steady_now]() {return steady_now;};
  FrontierExplorerCore time_limited(params, time_callbacks);
  time_limited.record_tag_ch2_input_refresh_failure();
  steady_now += 8'000'000'000;
  reason.clear();
  EXPECT_TRUE(time_limited.tag_ch2_input_refresh_budget_exhausted(&reason));
  EXPECT_EQ(reason, "INPUT_REFRESH_WALL_TIME_LIMIT");
}

TEST(ControlCoreSessionTests, StartExplorationSessionResetsSessionState)
{
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  FrontierExplorerCore core(FrontierExplorerCoreParams{}, callbacks);

  geometry_msgs::msg::PoseStamped persistent_start_pose;
  persistent_start_pose.pose = make_pose(2.0, 3.0);
  core.start_pose = persistent_start_pose;
  core.pending_frontier_sequence = {make_frontier(1.0, 1.0)};
  core.pending_frontier_selection_mode = "mrtsp";
  core.return_to_start_completed = true;
  core.no_frontiers_reported = true;
  core.frontier_suppression_ = std::make_unique<FrontierSuppression>(FrontierSuppressionConfig{});
  core.map = OccupancyGrid2d(build_grid(10, 10, 0));
  core.costmap = OccupancyGrid2d(build_grid(10, 10, 0));
  core.map_generation = 1;
  core.costmap_generation = 2;

  core.start_exploration_session();

  EXPECT_TRUE(core.exploration_enabled);
  ASSERT_TRUE(core.start_pose.has_value());
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.x, persistent_start_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.y, persistent_start_pose.pose.position.y);
  EXPECT_TRUE(core.pending_frontier_sequence.empty());
  EXPECT_TRUE(core.pending_frontier_selection_mode.empty());
  EXPECT_FALSE(core.return_to_start_completed);
  EXPECT_FALSE(core.no_frontiers_reported);
  EXPECT_FALSE(core.map.has_value());
  EXPECT_FALSE(core.costmap.has_value());
  EXPECT_EQ(core.map_generation, 0);
  EXPECT_EQ(core.costmap_generation, 0);
  EXPECT_FALSE(core.frontier_suppression_);
}

TEST(ControlCoreSessionTests, StopAndStartSessionsPreserveOriginalStartPose)
{
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  FrontierExplorerCore core(FrontierExplorerCoreParams{}, callbacks);

  geometry_msgs::msg::PoseStamped persistent_start_pose;
  persistent_start_pose.pose = make_pose(4.0, 6.0);
  core.start_pose = persistent_start_pose;

  core.stop_exploration_session("test stop");
  ASSERT_TRUE(core.start_pose.has_value());
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.x, persistent_start_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.y, persistent_start_pose.pose.position.y);

  core.start_exploration_session();
  ASSERT_TRUE(core.start_pose.has_value());
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.x, persistent_start_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(core.start_pose->pose.position.y, persistent_start_pose.pose.position.y);
}

TEST(ControlCoreSessionTests, ImmediateStopBlocksQueuedGoalCallbacksAndReselection)
{
  int dispatch_calls = 0;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };

  FrontierExplorerCore core(FrontierExplorerCoreParams{}, callbacks);
  const auto active_frontier = make_frontier(2.0, 2.0, 10);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core.current_dispatch_id = 1;
  core.set_goal_state(GoalLifecycleState::ACTIVE);
  core.active_goal_kind = "frontier";
  core.active_goal_frontier = active_frontier;
  core.active_goal_frontiers = {active_frontier};
  core.goal_handle = fake_handle;

  core.stop_exploration_session("immediate stop");
  ASSERT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_FALSE(core.exploration_enabled);

  // A rejected asynchronous cancel must not reopen goal dispatch after Stop.
  fake_handle->resolve_cancel(false);
  const FrontierSequence replacement{make_frontier(4.0, 4.0, 10)};
  core.request_frontier_reselection(replacement, make_pose(1.0, 1.0), "mrtsp", "queued");
  core.request_frontier_reselection(replacement, make_pose(1.0, 1.0), "mrtsp", "queued");
  EXPECT_EQ(dispatch_calls, 0);

  // A queued terminal callback from the stopped goal must not schedule another goal either.
  core.get_result_callback(
    core.current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");
  EXPECT_EQ(dispatch_calls, 0);
}

TEST(ControlCoreSessionTests, GoalAcceptedAfterImmediateStopIsCanceledWithoutRedispatch)
{
  int dispatch_calls = 0;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };

  FrontierExplorerCore core(FrontierExplorerCoreParams{}, callbacks);
  const auto active_frontier = make_frontier(2.0, 2.0, 10);
  core.current_dispatch_id = 1;
  core.set_goal_state(GoalLifecycleState::SENDING);
  core.active_goal_kind = "frontier";
  core.active_goal_frontier = active_frontier;
  core.active_goal_frontiers = {active_frontier};

  core.stop_exploration_session("immediate stop while goal response is queued");
  auto late_handle = std::make_shared<FakeGoalHandle>();
  core.goal_response_callback(core.current_dispatch_id, late_handle, true, "");
  EXPECT_EQ(late_handle->cancel_calls, 1);

  late_handle->resolve_cancel(true);
  core.get_result_callback(
    core.current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_FALSE(core.exploration_enabled);
}

class FrontierControlNodeTests : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    helper_node_ = std::make_shared<rclcpp::Node>("frontier_control_test_helper");
    executor_->add_node(helper_node_);
  }

  void TearDown() override
  {
    if (node_) {
      executor_->remove_node(node_);
      node_.reset();
    }
    if (helper_node_) {
      executor_->remove_node(helper_node_);
      helper_node_.reset();
    }
    executor_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void create_node(
    bool autostart,
    bool control_service_enabled = true,
    const std::string & decision_mode = "original_mrtsp",
    bool baseline_fallback_enabled = false,
    bool legacy_decision_path_enabled = false,
    const std::string & selection_strategy = "")
  {
    const std::string effective_strategy = selection_strategy.empty() ?
      (decision_mode == "tag_ch2_refinement" ? "FULL_PLANCOST_DA_DIRECTION_V1" : "original_mrtsp") :
      selection_strategy;
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("autostart", autostart),
      rclcpp::Parameter("control_service_enabled", control_service_enabled),
      rclcpp::Parameter("completion_event_enabled", false),
      rclcpp::Parameter("frontier_suppression_enabled", false),
      rclcpp::Parameter("tag_ch2_decision_mode", decision_mode),
      rclcpp::Parameter("tag_ch2_selection_strategy", effective_strategy),
      rclcpp::Parameter("tag_ch2_baseline_fallback_enabled", baseline_fallback_enabled),
      rclcpp::Parameter("tag_ch2_legacy_decision_path_enabled", legacy_decision_path_enabled),
    });
    node_ = std::make_shared<FrontierExplorerNode>(options);
    executor_->add_node(node_);
  }

  std::shared_ptr<ControlExploration::Response> call_control_service(
    uint8_t action,
    double delay_seconds = 0.0,
    bool quit_after_stop = false)
  {
    auto client = helper_node_->create_client<ControlExploration>("/control_exploration");
    if (!client->wait_for_service(std::chrono::seconds(2))) {
      ADD_FAILURE() << "control_exploration service did not become ready";
      return nullptr;
    }

    auto request = std::make_shared<ControlExploration::Request>();
    request->action = action;
    request->delay_seconds = static_cast<float>(delay_seconds);
    request->quit_after_stop = quit_after_stop;

    auto future = client->async_send_request(request);
    if (
      executor_->spin_until_future_complete(future, std::chrono::seconds(2)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      ADD_FAILURE() << "control_exploration service call timed out";
      return nullptr;
    }
    return future.get();
  }

  bool wait_for_condition(
    const std::function<bool()> & predicate,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(1000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    executor_->spin_some();
    return predicate();
  }

  bool wait_for_control_service_availability(
    bool expected_available,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(1000))
  {
    auto client = helper_node_->create_client<ControlExploration>("/control_exploration");
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some();
      const bool available = client->wait_for_service(std::chrono::milliseconds(0));
      if (available == expected_available) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    executor_->spin_some();
    return client->wait_for_service(std::chrono::milliseconds(0)) == expected_available;
  }

  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Node::SharedPtr helper_node_;
  std::shared_ptr<FrontierExplorerNode> node_;
};

TEST_F(FrontierControlNodeTests, V633DRejectsCrossedStrategies)
{
  EXPECT_THROW(create_node(false, true, "original_mrtsp", false, false,
    "FULL_PLANCOST_DA_DIRECTION_V1"), std::invalid_argument);
  EXPECT_THROW(create_node(false, true, "tag_ch2_refinement", false, false,
    "original_mrtsp"), std::invalid_argument);
}

TEST_F(FrontierControlNodeTests, GridLookupUsesMapStampAndInverseDirection)
{
  create_node(false);
  FrontierExplorerNodeTestAccess::check_grid_time(*node_);
}

TEST_F(FrontierControlNodeTests, FrontierExhaustedBoundaryPublishedOncePerEpisode)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("autostart", false),
    rclcpp::Parameter("control_service_enabled", false),
    rclcpp::Parameter("use_sim_time", true),
    rclcpp::Parameter("episode_boundary_observation_enabled", true),
    rclcpp::Parameter("episode_boundary_episode_id", "episode-observation-test"),
    rclcpp::Parameter("completion_event_enabled", false),
    rclcpp::Parameter("frontier_suppression_enabled", false)});
  node_ = std::make_shared<FrontierExplorerNode>(options);
  executor_->add_node(node_);
  std::vector<std_msgs::msg::String> events;
  auto sub = helper_node_->create_subscription<std_msgs::msg::String>(
    "/explore/episode_boundary_event", rclcpp::QoS(10).reliable().transient_local(),
    [&events](std_msgs::msg::String::ConstSharedPtr msg) {events.push_back(*msg);});
  auto clock_pub = helper_node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  rosgraph_msgs::msg::Clock clock; clock.clock.sec = 1; clock_pub->publish(clock);
  for (int i = 0; i < 10; ++i) {executor_->spin_some();}
  FrontierExplorerNodeTestAccess::trigger_exploration_complete(*node_);
  FrontierExplorerNodeTestAccess::trigger_exploration_complete(*node_);
  for (int i = 0; i < 20; ++i) {executor_->spin_some();}
  ASSERT_EQ(events.size(), 1U);
  EXPECT_NE(events.front().data.find("FRONTIER_EXHAUSTED"), std::string::npos);
}

TEST_F(FrontierControlNodeTests, CurrentUnconfirmedTagCh2ResultsSafetyBlockProductionNode)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  const auto frontier = make_frontier(2.0, 3.0, 10);

  for (const auto status : {
      msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED,
      msg::TagCh2DecisionResult::STATUS_NO_VALID_DECISION})
  {
    FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(*node_, batch, 11U, frontier);
    auto result = make_tag_ch2_result(status, false);
    result.lightweight_noncertified_estimate = true;
    FrontierExplorerNodeTestAccess::receive(*node_, result);
    EXPECT_FALSE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
    EXPECT_FALSE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));
  }
}

TEST_F(FrontierControlNodeTests, RejectsTagCh2SourceSequenceMappingMismatch)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 11U, make_frontier(2.0, 3.0, 10));
  auto result = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true, 11U);
  result.selected_source_index = 77U;
  result.lightweight_noncertified_estimate = true;
  FrontierExplorerNodeTestAccess::receive(*node_, result);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::goal_in_progress(*node_));
}

TEST_F(FrontierControlNodeTests, RecoveryDoesNotImplicitlySelectBaselineMode)
{
  create_node(false, true, "tag_ch2_refinement", true);
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 31U, make_frontier(2.0, 3.0, 10));
  auto timeout = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_NO_VALID_DECISION, true, 31U);
  timeout.reason = "PREPARATION_TIMEOUT";
  FrontierExplorerNodeTestAccess::receive(*node_, timeout);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));

}

TEST_F(FrontierControlNodeTests, FullPlanCostUnusablePartialDoesNotRequestBaselineFallback)
{
  create_node(false, true, "tag_ch2_refinement", true, false,
    "FULL_PLANCOST_DA_DIRECTION_V1");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 33U, make_frontier(2.0, 3.0, 10));
  auto unusable = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_NO_VALID_DECISION, true, 33U);
  unusable.full_plancost_status =
    msg::TagCh2DecisionResult::FULL_STATUS_PARTIAL_MATRIX_UNUSABLE;
  unusable.reason = "PARTIAL_MATRIX_UNUSABLE:NO_EXACT_K_SEQUENCE";
  unusable.decision_reason_code =
    msg::TagCh2DecisionResult::REASON_PARTIAL_MATRIX_UNUSABLE;
  FrontierExplorerNodeTestAccess::receive(*node_, unusable);
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_available(*node_));
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::recovery_waiting(*node_));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::nonrefresh_failure_count(*node_), 1U);
}

TEST_F(FrontierControlNodeTests, InputRefreshDoesNotSelectBaselineRequestMode)
{
  create_node(false, true, "tag_ch2_refinement", true);
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 32U, make_frontier(2.0, 3.0, 10));
  auto raw_only = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_NO_VALID_DECISION, true, 32U);
  raw_only.status = msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED;
  raw_only.reason = "HARD_INVALIDATION:FINAL_OUTPUT_CURRENCY_CHECK:INPUT_REFRESH_REQUIRED:FORMAL_MAP_OR_COST_CHANGE";
  raw_only.recoverable_raw_cost_change = true;
  FrontierExplorerNodeTestAccess::receive(*node_, raw_only);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));
}

TEST_F(FrontierControlNodeTests, DuplicateInputRefreshResultDoesNotRepeatRecoveryAccounting)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 41U, make_frontier(2.0, 3.0, 10));
  auto refresh = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED, true, 41U);
  refresh.reason = "HARD_INVALIDATION:INITIAL_FREEZE_ACQUIRE:INPUT_REFRESH_REQUIRED:FORMAL_MAP_OR_COST_CHANGE";
  refresh.recoverable_raw_cost_change = true;

  FrontierExplorerNodeTestAccess::receive(*node_, refresh);
  ASSERT_EQ(FrontierExplorerNodeTestAccess::input_refresh_failure_count(*node_), 1U);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::nonrefresh_failure_count(*node_), 0U);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::recovery_waiting(*node_));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 0);

  FrontierExplorerNodeTestAccess::receive(*node_, refresh);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::input_refresh_failure_count(*node_), 1U);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::nonrefresh_failure_count(*node_), 0U);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::recovery_waiting(*node_));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 0);

  auto newer_batch = batch;
  newer_batch.batch_id = 43U;
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, newer_batch, 42U, make_frontier(2.0, 3.0, 10));
  auto late = refresh;
  late.batch_id = batch.batch_id;
  late.decision_id = 41U;
  FrontierExplorerNodeTestAccess::receive(*node_, late);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::input_refresh_failure_count(*node_), 1U);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 0);
}

TEST_F(FrontierControlNodeTests, DuplicateNonrefreshResultDoesNotRepeatFailureAccounting)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 51U, make_frontier(2.0, 3.0, 10));
  auto failure = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_NO_VALID_DECISION, true, 51U);
  failure.recoverable_raw_cost_change = false;
  failure.reason = "HARD_INVALIDATION:INITIAL_FREEZE_ACQUIRE:NONRECOVERABLE_CURRENCY_INVALIDATION";

  FrontierExplorerNodeTestAccess::receive(*node_, failure);
  ASSERT_EQ(FrontierExplorerNodeTestAccess::nonrefresh_failure_count(*node_), 1U);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::input_refresh_failure_count(*node_), 0U);
  FrontierExplorerNodeTestAccess::receive(*node_, failure);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::nonrefresh_failure_count(*node_), 1U);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::input_refresh_failure_count(*node_), 0U);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 0);
}

TEST_F(FrontierControlNodeTests, RestartRequiredRefreshesInputInsteadOfUsingOldGoal)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 11U, make_frontier(2.0, 3.0, 10));
  auto refresh = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED, true, 11U);
  refresh.reason = "HARD_INVALIDATION:DECISION_CURRENCY_CHECK:INPUT_REFRESH_REQUIRED:FORMAL_MAP_OR_COST_CHANGE";
  refresh.recoverable_raw_cost_change = true;
  FrontierExplorerNodeTestAccess::receive(*node_, refresh);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::goal_in_progress(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));
}

TEST_F(FrontierControlNodeTests, StaleUnconfirmedTagCh2ResultDoesNotBlockCurrentDecision)
{
  create_node(false, true, "tag_ch2_refinement");
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 11U, make_frontier(2.0, 3.0, 10));

  const auto stale = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, false, 10U);
  FrontierExplorerNodeTestAccess::receive(*node_, stale);

  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));
}

TEST_F(FrontierControlNodeTests, FakeNavigateActionBindsDecisionDispatchUuidAndTerminalResult)
{
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  std::vector<std::string> server_goal_uuids;
  std::vector<geometry_msgs::msg::PoseStamped> server_goal_poses;
  auto uuid_string = [](const rclcpp_action::GoalUUID & uuid) {
      std::ostringstream out;
      out << std::hex << std::setfill('0');
      for (const auto byte : uuid) {
        out << std::setw(2) << static_cast<unsigned int>(byte);
      }
      return out.str();
    };
  auto server = rclcpp_action::create_server<NavigateToPose>(
    helper_node_,
    "/navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [&server_goal_uuids, &server_goal_poses, uuid_string](const std::shared_ptr<GoalHandle> handle) {
      server_goal_uuids.push_back(uuid_string(handle->get_goal_id()));
      server_goal_poses.push_back(handle->get_goal()->pose);
      handle->succeed(std::make_shared<NavigateToPose::Result>());
    });
  ASSERT_NE(server, nullptr);

  create_node(false, true, "tag_ch2_refinement", false, true);
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 11U, make_frontier(2.0, 3.0, 10));
  const auto result = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true);
  FrontierExplorerNodeTestAccess::receive(*node_, result);

  ASSERT_TRUE(wait_for_condition([&server_goal_uuids]() {return server_goal_uuids.size() == 1U;},
      std::chrono::milliseconds(3000)));
  ASSERT_TRUE(wait_for_condition([this]() {
      return !FrontierExplorerNodeTestAccess::goal_in_progress(*node_);
    }, std::chrono::milliseconds(3000)));
  const int first_dispatch = FrontierExplorerNodeTestAccess::current_dispatch_id(*node_);
  ASSERT_EQ(first_dispatch, 1);
  ASSERT_EQ(server_goal_poses.size(), 1U);
  EXPECT_DOUBLE_EQ(server_goal_poses.front().pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(server_goal_poses.front().pose.position.y, 3.0);
  EXPECT_EQ(
    FrontierExplorerNodeTestAccess::goal_uuid(*node_, first_dispatch),
    server_goal_uuids.front());

  // A new navigation opportunity establishes a newer dispatch.  A terminal
  // callback for the old dispatch must not alter its lifecycle.
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 12U, make_frontier(2.0, 3.0, 10));
  auto second = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true, 12U);
  FrontierExplorerNodeTestAccess::receive(*node_, second);
  ASSERT_TRUE(wait_for_condition([&server_goal_uuids]() {return server_goal_uuids.size() == 2U;},
      std::chrono::milliseconds(3000)));
  ASSERT_TRUE(wait_for_condition([this]() {
      return !FrontierExplorerNodeTestAccess::goal_in_progress(*node_);
    }, std::chrono::milliseconds(3000)));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 2);
  FrontierExplorerNodeTestAccess::deliver_late_result(*node_, first_dispatch);
  EXPECT_EQ(FrontierExplorerNodeTestAccess::current_dispatch_id(*node_), 2);
  EXPECT_TRUE(FrontierExplorerNodeTestAccess::exploration_enabled(*node_));
  EXPECT_EQ(FrontierExplorerNodeTestAccess::goal_uuid(*node_, 2), server_goal_uuids.back());
}

TEST_F(FrontierControlNodeTests, RosDecisionBridgePublishesRequestReceivesResultAndRefreshes)
{
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  std::size_t dispatch_count = 0U;
  auto server = rclcpp_action::create_server<NavigateToPose>(
    helper_node_, "/navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&dispatch_count](const std::shared_ptr<GoalHandle> handle) {
      ++dispatch_count;
      handle->succeed(std::make_shared<NavigateToPose::Result>());
    });
  ASSERT_NE(server, nullptr);

  create_node(true, true, "tag_ch2_refinement", false, true);
  const auto batch = make_tag_ch2_batch();
  auto frontier = make_frontier(2.0, 3.0, 10);
  frontier.center_cell = {2, 3};
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(*node_, batch, 61U, frontier);

  // Observe the production request publisher rather than constructing a
  // parallel test protocol.  The request is generated by the node's formal
  // requestTagCh2Decision() path and retains the frozen source mapping.
  std::vector<msg::TagCh2DecisionRequest> requests;
  auto request_sub = helper_node_->create_subscription<msg::TagCh2DecisionRequest>(
    "/explore/tag_ch2/decision_request", rclcpp::QoS(10).reliable(),
    [&requests](msg::TagCh2DecisionRequest::ConstSharedPtr message) {
      requests.push_back(*message);
    });
  ASSERT_TRUE(FrontierExplorerNodeTestAccess::request_decision(
    *node_, 61U, make_pose(1.0, 1.0), FrontierSequence{frontier}));
  ASSERT_TRUE(wait_for_condition([&requests]() {return requests.size() == 1U;}));
  ASSERT_EQ(requests.front().decision_id, 61U);
  ASSERT_EQ(requests.front().batch_id, batch.batch_id);
  ASSERT_EQ(requests.front().source_indices.size(), 1U);
  EXPECT_EQ(requests.front().source_indices.front(), 7U);

  auto result_pub = helper_node_->create_publisher<msg::TagCh2DecisionResult>(
    "/explore/tag_ch2/decision_result", rclcpp::QoS(10).reliable());
  ASSERT_TRUE(wait_for_condition([&result_pub]() {return result_pub->get_subscription_count() > 0U;}));
  auto result = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true, 61U);
  result.reason = "ONLINE_SELECTED:ROS_BRIDGE";
  result_pub->publish(result);
  ASSERT_TRUE(wait_for_condition([&dispatch_count]() {return dispatch_count == 1U;}));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::waiting_decision(*node_));

  // A production restart result is delivered through the actual subscription
  // callback.  It must arm the bounded refresh timer, never request baseline
  // fallback, and clear the waiting gate before the next candidate pass.
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(*node_, batch, 62U, frontier);
  auto restart = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_RESTART_REQUIRED, true, 62U);
  restart.reason =
    "HARD_INVALIDATION:FINAL_OUTPUT_CURRENCY_CHECK:INPUT_REFRESH_REQUIRED:" \
    "FORMAL_MAP_OR_COST_CHANGE";
  restart.recoverable_raw_cost_change = true;
  result_pub->publish(restart);
  ASSERT_TRUE(wait_for_condition([this]() {
    return FrontierExplorerNodeTestAccess::recovery_waiting(*node_);
  }, std::chrono::milliseconds(1000)));
  ASSERT_TRUE(wait_for_condition([this]() {
    return !FrontierExplorerNodeTestAccess::recovery_waiting(*node_);
  }, std::chrono::milliseconds(1500)));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));

  // A late result from Decision 1 is stale and must not dispatch a second
  // goal after the refresh path has taken ownership of the lifecycle.
  auto stale = make_tag_ch2_result(
    msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true, 61U);
  result_pub->publish(stale);
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  executor_->spin_some();
  EXPECT_EQ(dispatch_count, 1U);
}

// This checks ROS callback routing only. Eligibility is computed from maps and
// candidates by test_ours_endgame, not supplied by this transport test.
TEST_F(FrontierControlNodeTests, OursBoundaryDoesNotEmitFrontierExhausted)
{
  std::vector<std::string> records;
  auto sub = helper_node_->create_subscription<std_msgs::msg::String>(
    "/explore/episode_boundary_event", rclcpp::QoS(10).reliable().transient_local(),
    [&records](const std_msgs::msg::String & msg) {records.push_back(msg.data);});
  const auto evidence = std::filesystem::temp_directory_path() /
    ("ours-endgame-routing-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directory(evidence);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("autostart", false),
    rclcpp::Parameter("ours_endgame_evidence_directory", evidence.string()),
    rclcpp::Parameter("episode_boundary_observation_enabled", true),
    rclcpp::Parameter("episode_boundary_episode_id", "endgame-routing")});
  node_ = std::make_shared<FrontierExplorerNode>(options); executor_->add_node(node_);
  ASSERT_TRUE(wait_for_condition([&sub]() {return sub->get_publisher_count() == 1U;}));
  FrontierExplorerNodeTestAccess::emit_ours_boundary(*node_);
  ASSERT_TRUE(wait_for_condition([&records]() {return !records.empty();}));
  ASSERT_EQ(records.size(), 1U);
  EXPECT_NE(records[0].find("OURS_SATISFICING_STOP"), std::string::npos);
  EXPECT_EQ(records[0].find("FRONTIER_EXHAUSTED"), std::string::npos);
  std::ifstream map_file(evidence / "ours_endgame_map_0.json");
  std::string content((std::istreambuf_iterator<char>(map_file)), std::istreambuf_iterator<char>());
  EXPECT_NE(content.find("\"stamp_ns\":10000000000"),std::string::npos);
  EXPECT_NE(content.find("\"data\":[-1,0,100,0]"),std::string::npos);
  EXPECT_TRUE(std::filesystem::is_regular_file(evidence / "ours_endgame_evaluations.jsonl"));
  std::ifstream reset_map_file(evidence / "ours_endgame_reset_map_1.json");
  std::string reset_map((std::istreambuf_iterator<char>(reset_map_file)), std::istreambuf_iterator<char>());
  EXPECT_NE(reset_map.find("\"data\":[-1,0,100,0]"), std::string::npos);
  std::ifstream reset_events_file(evidence / "ours_endgame_progress_resets.jsonl");
  std::string reset_events((std::istreambuf_iterator<char>(reset_events_file)), std::istreambuf_iterator<char>());
  EXPECT_NE(reset_events.find("MAP_ORIGIN_NON_CELL_SHIFT"), std::string::npos);
  std::ifstream progress_file(evidence / "ours_endgame_progress_observations.jsonl");
  std::string progress((std::istreambuf_iterator<char>(progress_file)), std::istreambuf_iterator<char>());
  EXPECT_NE(progress.find("tag_ch2_world_progress_observation_v1"), std::string::npos);
  std::filesystem::remove_all(evidence);
}

TEST_F(FrontierControlNodeTests, BaselineFallbackRemainsDisabledInFullPlanCostMode)
{
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  auto server = rclcpp_action::create_server<NavigateToPose>(
    helper_node_, "/navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [](const std::shared_ptr<GoalHandle> handle) {
      handle->succeed(std::make_shared<NavigateToPose::Result>());
    });
  ASSERT_NE(server, nullptr);
  create_node(false, true, "tag_ch2_refinement", true, true);
  const auto batch = make_tag_ch2_batch();
  FrontierExplorerNodeTestAccess::arm_tag_ch2_decision(
    *node_, batch, 21U, make_frontier(2.0, 3.0, 10));
  FrontierExplorerNodeTestAccess::request_baseline_fallback(*node_);
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_pending(*node_));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_available(*node_));
  FrontierExplorerNodeTestAccess::receive(
    *node_, make_tag_ch2_result(msg::TagCh2DecisionResult::STATUS_ONLINE_SELECTED, true, 21U));
  ASSERT_TRUE(wait_for_condition([this]() {
      return !FrontierExplorerNodeTestAccess::goal_in_progress(*node_);
    }, std::chrono::milliseconds(3000)));
  EXPECT_FALSE(FrontierExplorerNodeTestAccess::baseline_fallback_available(*node_));
}

TEST(ControlCliParserTests, ParsesImmediateStart)
{
  const auto parsed = parse_control_command_args({"start"});
  ASSERT_TRUE(parsed.ok);
  EXPECT_EQ(parsed.command.action, ControlExploration::Request::ACTION_START);
  EXPECT_DOUBLE_EQ(parsed.command.delay_seconds, 0.0);
  EXPECT_FALSE(parsed.command.quit_after_stop);
  EXPECT_EQ(parsed.command.service_name, "control_exploration");
}

TEST(ControlCliParserTests, ParsesDelayedStopWithQuit)
{
  const auto parsed = parse_control_command_args({"stop", "-t", "10", "-q"});
  ASSERT_TRUE(parsed.ok);
  EXPECT_EQ(parsed.command.action, ControlExploration::Request::ACTION_STOP);
  EXPECT_DOUBLE_EQ(parsed.command.delay_seconds, 10.0);
  EXPECT_TRUE(parsed.command.quit_after_stop);
}

TEST(ControlCliParserTests, RejectsQuitOnStart)
{
  const auto parsed = parse_control_command_args({"start", "-q"});
  EXPECT_FALSE(parsed.ok);
}

TEST_F(FrontierControlNodeTests, AutostartFalseKeepsSubscriptionsInactive)
{
  create_node(false);

  ASSERT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));
}

TEST_F(FrontierControlNodeTests, AutostartTrueCreatesSubscriptions)
{
  create_node(true);

  ASSERT_TRUE(wait_for_condition(
    [this]() { return node_->hasActiveExplorationSubscriptions(); },
    std::chrono::milliseconds(2000)));
}

TEST_F(FrontierControlNodeTests, ControlServiceCanBeDisabledWhenAutostartIsTrue)
{
  create_node(true, false);

  EXPECT_FALSE(node_->hasControlService());
  EXPECT_TRUE(wait_for_condition(
    [this]() { return node_->hasActiveExplorationSubscriptions(); },
    std::chrono::milliseconds(2000)));
  EXPECT_TRUE(wait_for_control_service_availability(false));
}

TEST_F(FrontierControlNodeTests, ColdIdleForcesControlServiceOn)
{
  create_node(false, false);

  EXPECT_TRUE(node_->hasControlService());
  EXPECT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));
  EXPECT_TRUE(wait_for_control_service_availability(true));
}

TEST_F(FrontierControlNodeTests, StartServiceActivatesSubscriptions)
{
  create_node(false);

  const auto response = call_control_service(ControlExploration::Request::ACTION_START);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->accepted);
  EXPECT_FALSE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_RUNNING);

  ASSERT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));
}

TEST_F(FrontierControlNodeTests, DelayedStartServiceActivatesSubscriptionsLater)
{
  create_node(false);

  const auto response = call_control_service(ControlExploration::Request::ACTION_START, 0.1);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->accepted);
  EXPECT_TRUE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_START_SCHEDULED);

  ASSERT_TRUE(wait_for_condition(
    [this]() { return node_->hasActiveExplorationSubscriptions(); },
    std::chrono::milliseconds(2000)));
}

TEST_F(FrontierControlNodeTests, StopServiceReturnsNodeToColdIdle)
{
  create_node(true);
  ASSERT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));

  const auto response = call_control_service(ControlExploration::Request::ACTION_STOP);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->accepted);
  EXPECT_FALSE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_IDLE);

  ASSERT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));
}

TEST_F(FrontierControlNodeTests, ControlStateTopicConfirmsApplicationStopBeforeCleanup)
{
  std::vector<std::string> states;
  auto subscription = helper_node_->create_subscription<std_msgs::msg::String>(
    "/explore/control_state", rclcpp::QoS(1).reliable().transient_local(),
    [&states](std_msgs::msg::String::ConstSharedPtr message) {
      states.push_back(message->data);
    });
  create_node(false);
  const auto start = call_control_service(ControlExploration::Request::ACTION_START);
  ASSERT_NE(start, nullptr);
  ASSERT_TRUE(start->accepted);
  ASSERT_TRUE(wait_for_condition([&states]() {
    return !states.empty() && states.back().find("\"state\":\"running\"") != std::string::npos;
  }));

  const auto stop = call_control_service(ControlExploration::Request::ACTION_STOP);
  ASSERT_NE(stop, nullptr);
  ASSERT_TRUE(stop->accepted);
  EXPECT_FALSE(stop->scheduled);
  ASSERT_TRUE(wait_for_condition([&states]() {
    return !states.empty() && states.back().find("\"state\":\"idle\"") != std::string::npos;
  }));
  ASSERT_FALSE(states.empty());
  EXPECT_NE(states.back().find("idle_after_stop"), std::string::npos);
  EXPECT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));
}

TEST_F(FrontierControlNodeTests, DelayedStopKeepsRunningUntilDeadline)
{
  create_node(true);
  ASSERT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));

  const auto response = call_control_service(ControlExploration::Request::ACTION_STOP, 0.2);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->accepted);
  EXPECT_TRUE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_STOP_SCHEDULED);

  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  executor_->spin_some();
  EXPECT_TRUE(node_->hasActiveExplorationSubscriptions());
  ASSERT_TRUE(wait_for_condition(
    [this]() { return !node_->hasActiveExplorationSubscriptions(); },
    std::chrono::milliseconds(1000)));
}

TEST_F(FrontierControlNodeTests, StartAfterCompletedImmediateStopRestartsExploration)
{
  create_node(true);
  ASSERT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));

  const auto stop_response = call_control_service(ControlExploration::Request::ACTION_STOP);
  ASSERT_NE(stop_response, nullptr);
  ASSERT_TRUE(stop_response->accepted);
  EXPECT_FALSE(stop_response->scheduled);
  EXPECT_EQ(stop_response->state, ControlExploration::Request::STATE_IDLE);
  ASSERT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));

  const auto start_response = call_control_service(ControlExploration::Request::ACTION_START);
  ASSERT_NE(start_response, nullptr);
  ASSERT_TRUE(start_response->accepted);
  EXPECT_FALSE(start_response->scheduled);
  EXPECT_EQ(start_response->state, ControlExploration::Request::STATE_RUNNING);
  EXPECT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));
}

TEST_F(FrontierControlNodeTests, DelayedStopIsRejectedWhileColdIdle)
{
  create_node(false);
  ASSERT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));

  const auto response = call_control_service(ControlExploration::Request::ACTION_STOP, 0.1);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->accepted);
  EXPECT_FALSE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_IDLE);
}

TEST_F(FrontierControlNodeTests, ImmediateStartClearsPendingScheduledStop)
{
  create_node(true);
  ASSERT_TRUE(wait_for_condition([this]() { return node_->hasActiveExplorationSubscriptions(); }));

  const auto scheduled_stop = call_control_service(ControlExploration::Request::ACTION_STOP, 0.2);
  ASSERT_NE(scheduled_stop, nullptr);
  ASSERT_TRUE(scheduled_stop->accepted);
  EXPECT_TRUE(scheduled_stop->scheduled);
  EXPECT_EQ(scheduled_stop->state, ControlExploration::Request::STATE_STOP_SCHEDULED);

  const auto start_response = call_control_service(ControlExploration::Request::ACTION_START);
  ASSERT_NE(start_response, nullptr);
  EXPECT_TRUE(start_response->accepted);
  EXPECT_FALSE(start_response->scheduled);
  EXPECT_EQ(start_response->state, ControlExploration::Request::STATE_RUNNING);

  ASSERT_TRUE(wait_for_condition(
    [this]() { return node_->hasActiveExplorationSubscriptions(); },
    std::chrono::milliseconds(500)));
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  executor_->spin_some();
  EXPECT_TRUE(node_->hasActiveExplorationSubscriptions());
}

TEST_F(FrontierControlNodeTests, StopWithQuitRequestsOnlyExplorerExit)
{
  create_node(false);
  ASSERT_TRUE(wait_for_condition([this]() { return !node_->hasActiveExplorationSubscriptions(); }));

  const auto response = call_control_service(
    ControlExploration::Request::ACTION_STOP,
    0.0,
    true);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  EXPECT_FALSE(response->scheduled);
  EXPECT_EQ(response->state, ControlExploration::Request::STATE_SHUTDOWN_PENDING);

  ASSERT_TRUE(wait_for_condition([this]() { return node_->quitRequested(); }));
  EXPECT_TRUE(rclcpp::ok());
}

}  // namespace
}  // namespace frontier_exploration_ros2
