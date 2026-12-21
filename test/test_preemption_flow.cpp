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
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{
namespace
{

// Covers goal-update/cancel/reselection/result lifecycle edges in FrontierExplorerCore.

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

class RecordingSelectionPolicy final : public IFrontierSelectionPolicy
{
public:
  void request_selection(FrontierSelectionContext context,
    SelectionCompletionCallback callback) override
  {
    ++request_count;
    last_trigger = context.trigger;
    PolicySelectionResult result;
    result.identity = context.identity;
    result.accepted = context.frontier_snapshot && !context.frontier_snapshot->frontiers.empty();
    result.status = "ONLINE_SELECTED";
    result.reason = "recording-policy";
    if (result.accepted) {
      result.ordered_frontiers.push_back(context.frontier_snapshot->frontiers.front());
    }
    callback(std::move(result));
  }

  void cancel_selection(const SelectionIdentity &) override {++cancel_count;}

  int request_count{0};
  int cancel_count{0};
  SelectionTrigger last_trigger{SelectionTrigger::INITIAL_SELECTION};
};

geometry_msgs::msg::Pose make_pose(double x = 0.0, double y = 0.0)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.w = 1.0;
  return pose;
}

nav_msgs::msg::OccupancyGrid build_grid(int width, int height, int default_value)
{
  // Shared synthetic grid builder for map/costmap-only unit scenarios.
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = "map";
  msg.info.width = static_cast<uint32_t>(width);
  msg.info.height = static_cast<uint32_t>(height);
  msg.info.resolution = 1.0;
  msg.info.origin.position.x = 0.0;
  msg.info.origin.position.y = 0.0;
  msg.info.origin.orientation.w = 1.0;
  msg.data.assign(static_cast<std::size_t>(width * height), static_cast<int8_t>(default_value));
  return msg;
}

FrontierCandidate make_frontier(double x, double y, int size = 1)
{
  return FrontierCandidate{{x, y}, {x, y}, size};
}

void set_cell(nav_msgs::msg::OccupancyGrid & msg, int x, int y, int value)
{
  const int width = static_cast<int>(msg.info.width);
  msg.data[static_cast<std::size_t>(y * width + x)] = static_cast<int8_t>(value);
}

std::unique_ptr<FrontierExplorerCore> make_preemption_core(std::vector<std::string> * info_logs = nullptr)
{
  // Creates an ACTIVE frontier-goal core so tests can exercise goal-update entrypoints directly.
  FrontierExplorerCoreParams params;
  params.goal_preemption_enabled = true;
  params.goal_skip_on_blocked_goal = true;
  params.goal_preemption_min_interval_s = 0.0;
  params.post_goal_settle_enabled = false;

  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose());
    };
  callbacks.log_info = [info_logs](const std::string & message) {
      if (info_logs != nullptr) {
        info_logs->push_back(message);
      }
    };
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};

  auto core = std::make_unique<FrontierExplorerCore>(params, callbacks);

  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 0);

  core->map = OccupancyGrid2d(map_msg);
  core->costmap = OccupancyGrid2d(costmap_msg);
  core->local_costmap.reset();
  core->map_generation = 1;
  core->costmap_generation = 1;
  core->local_costmap_generation = 1;

  core->set_goal_state(GoalLifecycleState::ACTIVE);
  core->active_goal_frontier = make_frontier(1.0, 1.0);
  core->active_goal_frontiers = {make_frontier(1.0, 1.0)};
  core->active_goal_kind = "frontier";
  core->active_goal_sent_time_ns = 0;
  core->current_dispatch_id = 1;

  return core;
}

// Replacement and cancellation policy behavior.
TEST(PreemptionFlowTests, ReselectionReplacementDispatchesWithoutCancel)
{
  std::vector<std::string> info_logs;
  auto core = make_preemption_core(&info_logs);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;

  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };

  FrontierSequence frontier_sequence{make_frontier(2.0, 2.0)};
  core->request_frontier_reselection(frontier_sequence, make_pose(), "mrtsp", "replacement");
  core->request_frontier_reselection(frontier_sequence, make_pose(), "mrtsp", "replacement");

  EXPECT_EQ(dispatch_calls, 1);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
}

TEST(PreemptionFlowTests, ThrottledMapProcessingCoalescesMultipleRawUpdatesIntoSingleProcessedRefresh)
{
  FrontierExplorerCoreParams params;
  params.map_processing_rate_hz = 5.0;
  params.post_goal_settle_enabled = false;
  params.return_to_start_on_complete = false;

  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};
  callbacks.wait_for_action_server = [](double) {return true;};

  int dispatch_calls = 0;
  int frontier_search_calls = 0;
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{2.0, 2.0}, {2.0, 2.0}, 10}};
      result.robot_map_cell = {1, 1};
      return result;
    };

  FrontierExplorerCore core(params, callbacks);
  auto costmap_msg = build_grid(20, 20, 0);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.costmap_generation = 1;

  core.ingestRawMapUpdate(OccupancyGrid2d(build_grid(20, 20, 0)));
  core.ingestRawMapUpdate(OccupancyGrid2d(build_grid(20, 20, 0)));
  ASSERT_TRUE(core.decision_map_dirty);

  core.processPendingMapUpdate();

  EXPECT_FALSE(core.decision_map_dirty);
  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(dispatch_calls, 1);

  core.processPendingMapUpdate();
  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(dispatch_calls, 1);
}

TEST(PreemptionFlowTests, UrgentRawMapUpdateDoesNotRefreshDecisionMapWhenPreemptionExitsEarly)
{
  auto core = make_preemption_core();
  core->params.goal_preemption_enabled = false;
  core->decision_map = OccupancyGrid2d(build_grid(20, 20, 0));
  core->decision_map_generation = 7;

  core->ingestRawMapUpdate(OccupancyGrid2d(build_grid(20, 20, 0)));
  ASSERT_TRUE(core->decision_map_dirty);

  core->handleUrgentRawMapUpdateForActiveGoal();

  EXPECT_TRUE(core->decision_map_dirty);
  EXPECT_EQ(core->decision_map_generation, 7);
}

TEST(PreemptionFlowTests, ReplacementDebounceTracksSelectedFrontierOnly)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;

  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };

  const FrontierCandidate selected_frontier{
    {2.0, 2.0},
    {2.0, 2.0},
    {2, 2},
    {2, 2},
    {2.0, 2.0},
    std::nullopt,
    6};
  const FrontierCandidate look_ahead_a{
    {4.0, 4.0},
    {4.0, 4.0},
    {4, 4},
    {4, 4},
    {4.0, 4.0},
    std::nullopt,
    6};
  const FrontierCandidate look_ahead_b{
    {6.0, 6.0},
    {6.0, 6.0},
    {6, 6},
    {6, 6},
    {6.0, 6.0},
    std::nullopt,
    6};

  const FrontierSequence first_sequence{selected_frontier, look_ahead_a};
  const FrontierSequence second_sequence{selected_frontier, look_ahead_b};

  core->request_frontier_reselection(first_sequence, make_pose(), "mrtsp", "replacement");
  core->request_frontier_reselection(second_sequence, make_pose(), "mrtsp", "replacement");

  EXPECT_EQ(dispatch_calls, 1);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
}

TEST(PreemptionFlowTests, BlockedGoalWithoutReplacementUsesExplicitCancel)
{
  std::vector<std::string> info_logs;
  std::vector<std::string> debug_logs;
  auto core = make_preemption_core(&info_logs);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->callbacks.log_debug = [&debug_logs](const std::string & message) {
      debug_logs.push_back(message);
    };

  auto blocked_costmap = build_grid(20, 20, 0);
  set_cell(blocked_costmap, 1, 1, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);

  core->callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      FrontierSearchResult result;
      result.frontiers.clear();
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(fake_handle->cancel_calls, 1);
  ASSERT_FALSE(debug_logs.empty());
  EXPECT_NE(debug_logs.back().find("no replacement frontier is available"), std::string::npos);
}

TEST(PreemptionFlowTests, BlockedGoalReplacementLogsSkipVerb)
{
  std::vector<std::string> info_logs;
  auto core = make_preemption_core(&info_logs);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->replacement_required_hits = 1;

  auto blocked_costmap = build_grid(20, 20, 0);
  set_cell(blocked_costmap, 1, 1, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);

  int dispatch_calls = 0;
  std::string dispatch_description;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls, &dispatch_description](
    const GoalDispatchRequest & request) {
      dispatch_calls += 1;
      dispatch_description = request.description;
    };
  core->callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  // Policy preemption is a two-step lifecycle: the replacement is queued,
  // then dispatched only after the active goal reaches a trusted terminal.
  EXPECT_EQ(fake_handle->cancel_calls, 1);
  core->get_result_callback(
    core->current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");

  EXPECT_EQ(dispatch_calls, 1);
  EXPECT_FALSE(dispatch_description.empty());
}

TEST(PreemptionFlowTests, TagCh2PreemptionReentersUnifiedTagDecisionAfterTrustedCancel)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  int tag_decision_requests = 0;
  std::uint64_t requested_decision_id = 0;
  auto native = std::make_shared<RecordingSelectionPolicy>();
  auto tag = std::make_shared<TagCh2SelectionPolicy>(
    [&tag_decision_requests, &requested_decision_id](
    std::uint64_t decision_id, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++tag_decision_requests;
      requested_decision_id = decision_id;
      return true;
    });
  core->params.selection_policy = native;
  core->params.tag_ch2_decision_mode = "tag_ch2_refinement";
  core->params.tag_ch2_selection_policy = tag;
  core->callbacks.request_tag_ch2_decision =
    [&tag_decision_requests, &requested_decision_id](
    std::uint64_t decision_id, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++tag_decision_requests;
      requested_decision_id = decision_id;
      return true;
    };
  core->exploration_enabled = true;
  core->decision_map = OccupancyGrid2d(build_grid(20, 20, 0));
  core->decision_map_generation = 1;
  FrontierSnapshot preemption_snapshot;
  preemption_snapshot.frontiers = {make_frontier(8.0, 8.0)};
  preemption_snapshot.robot_map_cell = {0, 0};
  preemption_snapshot.map_generation = 1;
  preemption_snapshot.decision_map_generation = 1;
  preemption_snapshot.costmap_generation = 1;
  preemption_snapshot.local_costmap_generation = 1;
  preemption_snapshot.min_goal_distance = core->params.frontier_candidate_min_goal_distance_m;
  core->frontier_snapshot = preemption_snapshot;
  auto blocked_costmap = build_grid(20, 20, 0);
  set_cell(blocked_costmap, 1, 1, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);
  core->callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &, const OccupancyGrid2d &, const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  // TAG preemption first cancels the old goal; it must not invoke the policy
  // directly with the legacy "preemption" identity.
  EXPECT_EQ(tag_decision_requests, 0);
  EXPECT_EQ(native->request_count, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 1);

  core->get_result_callback(
    core->current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");

  // The trusted terminal re-enters the ordinary TAG decision path, which
  // owns the production Session/Batch/Decision identity.
  EXPECT_EQ(tag_decision_requests, 1);
  EXPECT_GT(requested_decision_id, 0U);
  EXPECT_TRUE(core->tag_ch2_waiting_decision());
}

TEST(PreemptionFlowTests, TagCh2KeepsActiveGoalAcrossRepeatedValidMapUpdates)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.tag_ch2_decision_mode = "tag_ch2_refinement";
  int tag_decision_requests = 0;
  core->callbacks.request_tag_ch2_decision = [&tag_decision_requests](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++tag_decision_requests;
      return true;
    };
  const FrontierLike active_frontier = *core->active_goal_frontier;
  core->callbacks.frontier_search = [active_frontier](
    const geometry_msgs::msg::Pose &, const OccupancyGrid2d &, const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.frontiers = {active_frontier};
      result.robot_map_cell = {0, 0};
      return result;
    };

  for (int update = 0; update < 3; ++update) {
    core->consider_preempt_active_goal("map");
  }

  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_EQ(tag_decision_requests, 0);
  EXPECT_EQ(core->goal_state, GoalLifecycleState::ACTIVE);
}

TEST(PreemptionFlowTests, TagCh2RequiresStableReplacementBeforeCancel)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.tag_ch2_decision_mode = "tag_ch2_refinement";
  core->replacement_required_hits = 2;
  int tag_decision_requests = 0;
  core->callbacks.request_tag_ch2_decision = [&tag_decision_requests](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++tag_decision_requests;
      return true;
    };
  core->params.tag_ch2_selection_policy = std::make_shared<TagCh2SelectionPolicy>(
    [&tag_decision_requests](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
      ++tag_decision_requests;
      return true;
    });
  core->callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &, const OccupancyGrid2d &, const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &, double, bool) {
      FrontierSearchResult result;
      result.frontiers = {make_frontier(8.0, 8.0, 10)};
      result.robot_map_cell = {0, 0};
      return result;
    };

  std::string observation;
  core->callbacks.log_info = [&](const std::string & msg) {
      if (msg.find("PREEMPTION_SKIPPED_NO_STABLE_REPLACEMENT") != std::string::npos) {
        observation = msg;
      }
    };
  core->consider_preempt_active_goal("map");
  EXPECT_NE(observation.find("replacement_goal="), std::string::npos);
  EXPECT_NE(observation.find("hits=1 required=2"), std::string::npos);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_EQ(tag_decision_requests, 0);

  core->consider_preempt_active_goal("map");
  EXPECT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_EQ(tag_decision_requests, 0);
  EXPECT_EQ(core->goal_state, GoalLifecycleState::CANCELING);

  fake_handle->resolve_cancel(true);
  core->get_result_callback(
    core->current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");
  EXPECT_EQ(tag_decision_requests, 1);
  EXPECT_TRUE(core->tag_ch2_waiting_decision());
}

TEST(PreemptionFlowTests, EarlyZeroProbeFreshStableAndTrustedTerminal)
{
  for (const std::string mode : {"success", "off", "drift", "empty", "active", "boundary",
      "blocked", "stop", "changed_handle", "gain", "same_map", "unsafe_first"}) {
    SCOPED_TRACE(mode);
    auto core = make_preemption_core();
    auto handle = std::make_shared<FakeGoalHandle>();
    core->goal_handle = handle;
    core->params.tag_ch2_decision_mode = "tag_ch2_refinement";
    core->params.early_zero_recheck = mode != "off";
    core->params.goal_preemption_min_interval_s = 2.0;
    core->params.goal_preemption_lidar_range_m = 6.0;
    core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
    core->replacement_required_hits = 2;
    core->active_goal_frontier = make_frontier(mode == "boundary" ? 1.0 : 4.0, 0.0, 10);
    int64_t now = 5000000000LL;
    core->callbacks.now_ns = [&]() {return now;};
    int requests = 0;
    core->callbacks.request_tag_ch2_decision =
      [&](std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &) {
        ++requests;
        return true;
      };
    core->params.tag_ch2_selection_policy = std::make_shared<TagCh2SelectionPolicy>(
      core->callbacks.request_tag_ch2_decision);
    FrontierSequence pool{make_frontier(8.0, 8.0, 10)};
    core->callbacks.frontier_search = [&](const auto &, const auto &, const auto &,
      const auto &, double, bool) {
        FrontierSearchResult result;
        result.frontiers = pool;
        result.robot_map_cell = {0, 0};
        return result;
      };
    auto block = [&]() {
        auto grid = build_grid(20, 20, 0);
        set_cell(grid, 8, 8, 100);
        core->costmap = OccupancyGrid2d(grid);
        ++core->costmap_generation;
      };
    if (mode == "unsafe_first") {block();}
    core->consider_preempt_active_goal("map");
    const bool armed = mode != "off" && mode != "boundary" && mode != "unsafe_first";
    ASSERT_EQ(core->zero_probe_.has_value(), armed);
    now += 499999999LL;
    ++core->map_generation;
    core->consider_preempt_active_goal("map");
    EXPECT_EQ(handle->cancel_calls, 0);
    ++now;
    if (mode == "same_map") {core->map_generation = 1;}
    if (mode == "drift") {pool = {make_frontier(9.0, 8.0, 10)};}
    if (mode == "empty") {pool.clear();}
    if (mode == "active") {pool.push_back(*core->active_goal_frontier);}
    if (mode == "blocked") {block();}
    if (mode == "stop") {core->exploration_enabled = false;}
    if (mode == "changed_handle") {core->goal_handle = std::make_shared<FakeGoalHandle>();}
    if (mode == "gain") {
      auto grid = build_grid(20, 20, 0);
      set_cell(grid, 5, 0, -1);
      core->map = OccupancyGrid2d(grid);
      ASSERT_GT(core->active_goal_visible_reveal_length().value_or(0.0), 0.0);
    }
    core->frontier_snapshot.reset();
    core->consider_preempt_active_goal("map");
    EXPECT_EQ(requests, 0);
    EXPECT_EQ(handle->cancel_calls, mode == "success" ? 1 : 0);
    EXPECT_EQ(core->last_low_gain_reselection_time_ns.value_or(0), 5000000000LL);
    if (mode == "success") {
      ASSERT_EQ(core->goal_state, GoalLifecycleState::CANCELING);
      handle->resolve_cancel(true);
      EXPECT_EQ(requests, 0);
      core->get_result_callback(1, action_msgs::msg::GoalStatus::STATUS_CANCELED, 0, "");
      EXPECT_EQ(requests, 1);
    } else if (mode == "drift" || mode == "empty") {
      pool = {make_frontier(8.0, 8.0, 10)};
      ++core->map_generation;
      core->frontier_snapshot.reset();
      now += 500000000LL;
      core->consider_preempt_active_goal("map");
      EXPECT_EQ(handle->cancel_calls, 0);
      EXPECT_FALSE(core->zero_probe_.has_value());
    }
  }
}

TEST(PreemptionFlowTests, DispatchSkipsBlockedFrontierAndUsesNextSequenceTarget)
{
  FrontierExplorerCoreParams params;
  params.goal_skip_on_blocked_goal = true;
  params.occ_threshold = 60;

  FrontierExplorerCore core(params, FrontierExplorerCoreCallbacks{});
  auto costmap_msg = build_grid(20, 20, 0);
  set_cell(costmap_msg, 1, 1, 60);
  core.map = OccupancyGrid2d(build_grid(20, 20, 0));
  core.costmap = OccupancyGrid2d(costmap_msg);

  int dispatch_calls = 0;
  std::optional<GoalDispatchRequest> dispatched_request;
  core.callbacks.wait_for_action_server = [](double) {return true;};
  core.callbacks.dispatch_goal_request = [&dispatch_calls, &dispatched_request](
    const GoalDispatchRequest & request) {
      dispatch_calls += 1;
      dispatched_request = request;
    };

  const FrontierSequence frontier_sequence{
    make_frontier(1.0, 1.0),
    make_frontier(2.0, 2.0),
    make_frontier(3.0, 3.0),
  };

  EXPECT_TRUE(core.send_frontier_goal(frontier_sequence, make_pose(), "Sending frontier goal"));

  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_TRUE(dispatched_request.has_value());
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.x, 2.0, 1e-9);
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.y, 2.0, 1e-9);
  ASSERT_EQ(dispatched_request->frontier_sequence.size(), 2U);
  EXPECT_TRUE(core.are_frontiers_equivalent(
    dispatched_request->frontier_sequence.front(),
    make_frontier(2.0, 2.0)));
}

TEST(PreemptionFlowTests, MrtspDispatchAdjustsCloseTargetToClosestFarEnoughFreePoint)
{
  FrontierExplorerCoreParams params;
  params.frontier_selection_min_distance = 2.0;

  FrontierExplorerCore core(params, FrontierExplorerCoreCallbacks{});
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 100);
  set_cell(costmap_msg, 5, 5, 0);
  set_cell(costmap_msg, 7, 5, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);

  int dispatch_calls = 0;
  std::optional<GoalDispatchRequest> dispatched_request;
  core.callbacks.wait_for_action_server = [](double) {return true;};
  core.callbacks.dispatch_goal_request = [&dispatch_calls, &dispatched_request](
    const GoalDispatchRequest & request) {
      dispatch_calls += 1;
      dispatched_request = request;
    };

  const FrontierSequence frontier_sequence{
    FrontierCandidate{
      {5.0, 5.0},
      {5.0, 5.0},
      {5, 5},
      {5, 5},
      {5.0, 5.0},
      std::nullopt,
      8},
  };

  EXPECT_TRUE(core.send_frontier_goal(frontier_sequence, make_pose(5.1, 5.5), "Sending frontier goal"));

  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_TRUE(dispatched_request.has_value());
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.x, 7.5, 1e-9);
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.y, 5.5, 1e-9);
}

TEST(PreemptionFlowTests, MrtspDispatchSkipsReplacementPointsThatRemainTooCloseToTarget)
{
  FrontierExplorerCoreParams params;
  params.frontier_selection_min_distance = 2.0;

  FrontierExplorerCore core(params, FrontierExplorerCoreCallbacks{});
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 100);
  set_cell(costmap_msg, 5, 5, 0);  // The unadjusted center must pass the initial veto.
  set_cell(costmap_msg, 4, 3, 0);
  set_cell(costmap_msg, 7, 5, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);

  int dispatch_calls = 0;
  std::optional<GoalDispatchRequest> dispatched_request;
  core.callbacks.wait_for_action_server = [](double) {return true;};
  core.callbacks.dispatch_goal_request = [&dispatch_calls, &dispatched_request](
    const GoalDispatchRequest & request) {
      dispatch_calls += 1;
      dispatched_request = request;
    };

  const FrontierSequence frontier_sequence{
    FrontierCandidate{
      {5.0, 5.0},
      {5.0, 5.0},
      {5, 5},
      {5, 5},
      {5.0, 5.0},
      std::nullopt,
      8},
  };

  EXPECT_TRUE(core.send_frontier_goal(frontier_sequence, make_pose(5.1, 5.5), "Sending frontier goal"));

  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_TRUE(dispatched_request.has_value());
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.x, 7.5, 1e-9);
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.y, 5.5, 1e-9);
}

TEST(PreemptionFlowTests, EscapeModeRetriesWithoutMinDistanceFiltersAndBypassesDispatchAdjustment)
{
  FrontierExplorerCoreParams params;
  params.escape_enabled = true;
  params.frontier_candidate_min_goal_distance_m = 2.0;
  params.frontier_selection_min_distance = 2.0;
  params.return_to_start_on_complete = false;

  std::vector<double> observed_min_goal_distances;
  int dispatch_calls = 0;
  std::optional<GoalDispatchRequest> dispatched_request;

  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(5.1, 5.5));
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.dispatch_goal_request = [&dispatch_calls, &dispatched_request](
    const GoalDispatchRequest & request) {
      dispatch_calls += 1;
      dispatched_request = request;
    };
  callbacks.frontier_search = [&observed_min_goal_distances](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double min_goal_distance,
    bool)
    {
      observed_min_goal_distances.push_back(min_goal_distance);
      FrontierSearchResult result;
      result.robot_map_cell = {5, 5};
      if (min_goal_distance > 0.0) {
        return result;
      }
      result.frontiers = {make_frontier(5.0, 5.0, 8)};
      return result;
    };

  FrontierExplorerCore core(params, callbacks);
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 100);
  set_cell(costmap_msg, 5, 5, 0);
  set_cell(costmap_msg, 7, 5, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.map_generation = 1;
  core.costmap_generation = 1;

  core.try_send_next_goal();

  ASSERT_EQ(observed_min_goal_distances.size(), 2U);
  EXPECT_DOUBLE_EQ(observed_min_goal_distances[0], 2.0);
  EXPECT_DOUBLE_EQ(observed_min_goal_distances[1], 0.0);
  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_TRUE(dispatched_request.has_value());
  EXPECT_NE(dispatched_request->description.find("escape"), std::string::npos);
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.x, 5.0, 1e-9);
  EXPECT_NEAR(dispatched_request->goal_pose.pose.position.y, 5.0, 1e-9);
}

TEST(PreemptionFlowTests, EscapeModeDisabledDoesNotRetryWithoutMinDistanceFilters)
{
  FrontierExplorerCoreParams params;
  params.escape_enabled = false;
  params.frontier_candidate_min_goal_distance_m = 2.0;
  params.return_to_start_on_complete = false;

  std::vector<double> observed_min_goal_distances;
  int dispatch_calls = 0;

  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(5.1, 5.5));
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  callbacks.frontier_search = [&observed_min_goal_distances](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double min_goal_distance,
    bool)
    {
      observed_min_goal_distances.push_back(min_goal_distance);
      FrontierSearchResult result;
      result.robot_map_cell = {5, 5};
      if (min_goal_distance <= 0.0) {
        result.frontiers = {make_frontier(5.0, 5.0, 8)};
      }
      return result;
    };

  FrontierExplorerCore core(params, callbacks);
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.map_generation = 1;
  core.costmap_generation = 1;

  core.try_send_next_goal();

  ASSERT_EQ(observed_min_goal_distances.size(), 1U);
  EXPECT_DOUBLE_EQ(observed_min_goal_distances[0], 2.0);
  EXPECT_EQ(dispatch_calls, 0);
}

TEST(PreemptionFlowTests, FrontierCostStatusUsesConfiguredOccupancyThreshold)
{
  FrontierExplorerCoreParams params;
  params.goal_skip_on_blocked_goal = true;
  params.occ_threshold = 60;

  FrontierExplorerCore core(params, FrontierExplorerCoreCallbacks{});
  auto costmap_msg = build_grid(20, 20, 0);
  set_cell(costmap_msg, 1, 1, 55);
  core.map = OccupancyGrid2d(build_grid(20, 20, 0));
  core.costmap = OccupancyGrid2d(costmap_msg);

  const auto target = std::optional<FrontierLike>{make_frontier(1.0, 1.0)};
  EXPECT_FALSE(core.frontier_cost_status(target).has_value());

  set_cell(costmap_msg, 1, 1, 60);
  core.costmap = OccupancyGrid2d(costmap_msg);
  EXPECT_TRUE(core.frontier_cost_status(target).has_value());
}

TEST(PreemptionFlowTests, PreemptionCancelsActiveGoalAndDefersReselectionWhenSettleEnabled)
{
  std::vector<std::string> info_logs;
  FrontierExplorerCoreParams params;
  params.goal_preemption_enabled = true;
  params.goal_skip_on_blocked_goal = true;
  params.goal_preemption_min_interval_s = 0.0;
  params.post_goal_settle_enabled = true;
  params.post_goal_min_settle = 0.0;

  int64_t now_ns = 5'000'000'000;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = [&now_ns]() {
      now_ns += 100'000'000;
      return now_ns;
    };
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose());
    };
  callbacks.log_info = [&info_logs](const std::string & message) {
      info_logs.push_back(message);
    };
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};

  FrontierExplorerCore core(params, callbacks);
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.local_costmap.reset();
  core.map_generation = 1;
  core.costmap_generation = 1;
  core.local_costmap_generation = 1;
  core.set_goal_state(GoalLifecycleState::ACTIVE);
  core.active_goal_frontier = make_frontier(1.0, 1.0);
  core.active_goal_frontiers = {make_frontier(1.0, 1.0)};
  core.active_goal_kind = "frontier";
  core.active_goal_sent_time_ns = 0;
  core.current_dispatch_id = 1;

  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core.goal_handle = fake_handle;

  int dispatch_calls = 0;
  core.callbacks.wait_for_action_server = [](double) {return true;};
  core.callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core.callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };
  core.replacement_required_hits = 1;

  core.consider_preempt_active_goal("map");

  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 1);
  // A stable replacement is now retained until the trusted cancel/result
  // lifecycle advances; post-goal settle must not discard the replacement.
  EXPECT_FALSE(core.pending_frontier_sequence.empty());
  EXPECT_FALSE(core.awaiting_map_refresh);
  EXPECT_FALSE(core.post_goal_settle_active);
}

TEST(PreemptionFlowTests, SupersededResultCallbackDoesNotClearActiveState)
{
  auto core = make_preemption_core();
  core->current_dispatch_id = 2;
  core->set_goal_state(GoalLifecycleState::ACTIVE);

  core->get_result_callback(
    1,
    action_msgs::msg::GoalStatus::STATUS_SUCCEEDED,
    0,
    "");

  EXPECT_TRUE(core->goal_in_progress);
}

TEST(PreemptionFlowTests, LateRejectedCancelResponseDoesNotResurrectCompletedGoal)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;

  core->request_active_goal_cancel("cancel for completed goal race");
  ASSERT_EQ(fake_handle->cancel_calls, 1);
  ASSERT_TRUE(core->cancel_request_in_progress);
  ASSERT_EQ(core->goal_state, GoalLifecycleState::CANCELING);

  core->get_result_callback(
    core->current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");
  ASSERT_FALSE(core->goal_in_progress);
  ASSERT_FALSE(core->cancel_request_in_progress);

  fake_handle->resolve_cancel(false, "");

  EXPECT_FALSE(core->goal_in_progress);
  EXPECT_FALSE(core->cancel_request_in_progress);
  EXPECT_EQ(core->goal_state, GoalLifecycleState::IDLE);
}

TEST(PreemptionFlowTests, CostmapTriggerOnlyChecksBlockingAndSkipsReselection)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;

  auto blocked_costmap = build_grid(20, 20, 0);
  set_cell(blocked_costmap, 1, 1, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);

  int frontier_search_calls = 0;
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      return result;
    };

  core->consider_preempt_active_goal("costmap");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_TRUE(core->active_goal_blocked_reason.has_value());
}

TEST(PreemptionFlowTests, BlockedGoalSkipCanBeDisabledViaParameter)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_enabled = false;

  auto blocked_costmap = build_grid(20, 20, 0);
  set_cell(blocked_costmap, 1, 1, 100);
  core->costmap = OccupancyGrid2d(blocked_costmap);

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_FALSE(core->active_goal_blocked_reason.has_value());
}

TEST(PreemptionFlowTests, VisibleGainPreemptionCanBeDisabledViaParameter)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;

  int frontier_search_calls = 0;
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{2.0, 2.0}, {2.0, 2.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
}

TEST(PreemptionFlowTests, VisibleGainGateSkipsSnapshotSearchWhenGoalStillHasVisibleReveal)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_lidar_range_m = 6.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};

  auto map_msg = build_grid(12, 12, -1);
  for (int x = 0; x <= 4; ++x) {
    set_cell(map_msg, x, 5, 0);
  }
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_TRUE(core->pending_frontier_sequence.empty());
}

TEST(PreemptionFlowTests, VisibleGainGateSkipsSmallClusterEvenBelowMinRevealThreshold)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_lidar_range_m = 6.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_lidar_min_reveal_length_m = 2.0;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 1};
  core->active_goal_frontiers = {*core->active_goal_frontier};

  auto map_msg = build_grid(12, 12, -1);
  for (int x = 0; x <= 4; ++x) {
    set_cell(map_msg, x, 5, 0);
  }
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_TRUE(core->pending_frontier_sequence.empty());
}

TEST(PreemptionFlowTests, VisibleGainExhaustionUsesStableSnapshotReplacement)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.selection_policy = std::make_shared<RecordingSelectionPolicy>();
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_lidar_range_m = 4.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
  core->replacement_required_hits = 2;
  const FrontierCandidate active_frontier{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontier = active_frontier;
  core->active_goal_frontiers = {*core->active_goal_frontier};

  auto map_msg = build_grid(12, 12, 0);
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_TRUE(core->pending_frontier_sequence.empty());

  // Complete the second observation through the same replacement debounce
  // helper used by the production policy callback.  The outer scheduler may
  // suppress an identical snapshot after the first observation.
  EXPECT_TRUE(core->has_stable_replacement_candidate(
    FrontierSequence{make_frontier(8.0, 8.0, 8)}));

  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
}

TEST(PreemptionFlowTests, LowGainPreemptionWaitsForStableReplacement)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.selection_policy = std::make_shared<RecordingSelectionPolicy>();
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_min_interval_s = 0.5;
  core->params.goal_preemption_lidar_range_m = 4.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
  core->replacement_required_hits = 2;

  const FrontierCandidate active_frontier{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontier = active_frontier;
  core->active_goal_frontiers = {*core->active_goal_frontier};

  auto map_msg = build_grid(12, 12, 0);
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  core->callbacks.frontier_search = [&frontier_search_calls, active_frontier](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_TRUE(core->pending_frontier_sequence.empty());

  EXPECT_TRUE(core->has_stable_replacement_candidate(
    FrontierSequence{make_frontier(8.0, 8.0, 8)}));

  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
}

TEST(PreemptionFlowTests, CompletionDistanceTreatsNearFrontierAsCompleteWithVisibleGainGate)
{
  std::vector<std::string> info_logs;
  auto core = make_preemption_core(&info_logs);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_lidar_range_m = 6.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
  core->replacement_required_hits = 1;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(3.1, 5.0));
    };

  auto map_msg = build_grid(12, 12, -1);
  for (int x = 0; x <= 4; ++x) {
    set_cell(map_msg, x, 5, 0);
  }
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {
        FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8},
        FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_TRUE(core->distance_completed_frontier.has_value());
}

TEST(PreemptionFlowTests, CompletionDistanceIsDisabledAtZero)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = true;
  core->params.goal_preemption_lidar_range_m = 6.0;
  core->params.goal_preemption_lidar_fov_deg = 90.0;
  core->params.goal_preemption_lidar_ray_step_deg = 1.0;
  core->params.goal_preemption_complete_if_within_m = 0.0;
  core->params.goal_preemption_lidar_min_reveal_length_m = 0.5;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(3.1, 5.0));
    };

  auto map_msg = build_grid(12, 12, -1);
  for (int x = 0; x <= 4; ++x) {
    set_cell(map_msg, x, 5, 0);
  }
  core->map = OccupancyGrid2d(map_msg);

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(dispatch_calls, 0);
}

TEST(PreemptionFlowTests, CompletionDistanceTriggersWhenVisibleGainPreemptionDisabled)
{
  std::vector<std::string> info_logs;
  auto core = make_preemption_core(&info_logs);
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->replacement_required_hits = 1;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(3.1, 5.0));
    };

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {
        FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8},
        FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_TRUE(core->distance_completed_frontier.has_value());
}

TEST(PreemptionFlowTests, CompletionDistanceUsesDispatchedGoalPointRatherThanCentroid)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->active_goal_frontier = FrontierCandidate{
    {5.0, 5.0},
    {4.0, 5.0},
    {4, 5},
    {4, 5},
    {4.0, 5.0},
    std::pair<double, double>{4.0, 5.0},
    8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(4.1, 5.0));
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_TRUE(core->distance_completed_frontier.has_value());
}

TEST(PreemptionFlowTests, CompletionDistanceUsesAdjustedDispatchPoseRatherThanOriginalFrontierPoint)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {4.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->active_goal_pose.emplace();
  core->active_goal_pose->header.frame_id = "map";
  core->active_goal_pose->pose = make_pose(6.0, 5.0);
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(4.1, 5.0));
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(fake_handle->cancel_calls, 0);
  EXPECT_FALSE(core->distance_completed_frontier.has_value());
}

TEST(PreemptionFlowTests, CompletionDistanceDoesNotReselectWhenOutsideThresholdAndPreemptionDisabled)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(2.0, 5.0));
    };

  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{8.0, 8.0}, {8.0, 8.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(frontier_search_calls, 0);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(fake_handle->cancel_calls, 0);
}

TEST(PreemptionFlowTests, CompletionDistanceRedispatchGuardUsesCompletedGoalPointRatherThanCentroid)
{
  auto core = make_preemption_core();
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->params.frontier_candidate_min_goal_distance_m = 0.0;
  core->set_goal_state(GoalLifecycleState::IDLE);
  core->distance_completed_frontier = FrontierCandidate{
    {5.0, 5.0},
    {4.0, 5.0},
    {4, 5},
    {4, 5},
    {4.0, 5.0},
    std::pair<double, double>{4.0, 5.0},
    8};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(4.1, 5.0));
    };

  double observed_min_goal_distance = -1.0;
  core->callbacks.frontier_search = [&observed_min_goal_distance](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double min_goal_distance,
    bool)
    {
      observed_min_goal_distance = min_goal_distance;
      FrontierSearchResult result;
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->try_send_next_goal();

  EXPECT_DOUBLE_EQ(observed_min_goal_distance, 0.25);
  EXPECT_TRUE(core->distance_completed_frontier.has_value());
}

TEST(PreemptionFlowTests, CompletionDistanceCancelsWithoutReplacementAndAvoidsRedispatch)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;
  core->params.goal_preemption_enabled = false;
  core->params.goal_skip_on_blocked_goal = false;
  core->params.goal_preemption_complete_if_within_m = 0.25;
  core->replacement_required_hits = 1;
  core->active_goal_frontier = FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8};
  core->active_goal_frontiers = {*core->active_goal_frontier};
  core->callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(3.1, 5.0));
    };

  int completion_calls = 0;
  int frontier_search_calls = 0;
  int dispatch_calls = 0;
  core->callbacks.on_exploration_complete = [&completion_calls]() {
      completion_calls += 1;
    };
  core->callbacks.wait_for_action_server = [](double) {return true;};
  core->callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double min_goal_distance,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      if (min_goal_distance >= 0.25) {
        result.robot_map_cell = {0, 0};
        return result;
      }
      result.frontiers = {FrontierCandidate{{4.0, 5.0}, {3.0, 5.0}, 8}};
      result.robot_map_cell = {0, 0};
      return result;
    };

  core->consider_preempt_active_goal("map");

  EXPECT_EQ(fake_handle->cancel_calls, 1);
  EXPECT_EQ(dispatch_calls, 0);
  ASSERT_TRUE(core->distance_completed_frontier.has_value());

  core->get_result_callback(
    core->current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_CANCELED,
    0,
    "");
  core->try_send_next_goal();

  EXPECT_EQ(frontier_search_calls, 1);
  EXPECT_EQ(dispatch_calls, 0);
  EXPECT_EQ(completion_calls, 1);
  EXPECT_TRUE(core->return_to_start_completed);
}

TEST(PreemptionFlowTests, ReturnSuccessInvokesEpisodeBoundaryObserverOnce)
{
  FrontierExplorerCoreParams params;
  params.return_to_start_on_complete = true;
  params.post_goal_settle_enabled = false;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{5'000'000'000};};
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(4.0, 4.0));
    };
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};
  int dispatch_calls = 0;
  int observed_dispatch_id = 0;
  int observer_calls = 0;
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  callbacks.on_return_to_start_succeeded = [&observer_calls, &observed_dispatch_id](int dispatch_id) {
      observer_calls += 1;
      observed_dispatch_id = dispatch_id;
    };

  FrontierExplorerCore core(params, callbacks);
  core.start_pose = geometry_msgs::msg::PoseStamped{};
  core.start_pose->pose = make_pose(0.0, 0.0);
  core.handle_exploration_complete(make_pose(4.0, 4.0));
  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_EQ(core.current_dispatch_id, 1);
  EXPECT_EQ(core.active_goal_kind, "return_to_start");

  core.get_result_callback(
    core.current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_SUCCEEDED,
    0,
    "");
  EXPECT_EQ(observer_calls, 1);
  EXPECT_EQ(observed_dispatch_id, 1);
  EXPECT_TRUE(core.return_to_start_completed);
}

// Queue/lifecycle and completion gating behavior.
TEST(PreemptionFlowTests, ReplacementQueueStaysSingleWithLatestSequence)
{
  auto core = make_preemption_core();
  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core->goal_handle = fake_handle;

  core->replacement_required_hits = 1;
  core->callbacks.wait_for_action_server = [](double) {return false;};

  FrontierSequence first{make_frontier(2.0, 2.0)};
  FrontierSequence second{make_frontier(3.0, 3.0)};

  core->request_frontier_reselection(first, make_pose(), "mrtsp", "first");
  core->request_frontier_reselection(second, make_pose(), "mrtsp", "second");

  EXPECT_TRUE(core->are_frontier_sequences_equivalent(core->pending_frontier_sequence, second));
}

TEST(PreemptionFlowTests, ReturnToStartCompletedStopsFurtherFrontierSearch)
{
  auto core = make_preemption_core();
  core->set_goal_state(GoalLifecycleState::IDLE);
  core->return_to_start_completed = true;

  int frontier_search_calls = 0;
  core->callbacks.frontier_search = [&frontier_search_calls](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      frontier_search_calls += 1;
      FrontierSearchResult result;
      return result;
    };

  core->try_send_next_goal();

  EXPECT_EQ(frontier_search_calls, 0);
}

TEST(PreemptionFlowTests, GoalSucceededWaitsForCooldownAndMapUpdateBeforeProgressing)
{
  FrontierExplorerCoreParams params;
  params.post_goal_settle_enabled = true;
  params.post_goal_min_settle = 0.25;
  params.return_to_start_on_complete = false;

  int64_t now_ns = 1'000'000'000;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = [&now_ns]() {
      now_ns += 100'000'000;  // 0.1s
      return now_ns;
    };
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};
  callbacks.wait_for_action_server = [](double) {return true;};

  int dispatch_calls = 0;
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{2.0, 2.0}, {2.0, 2.0}, 10}};
      result.robot_map_cell = {1, 1};
      return result;
    };

  FrontierExplorerCore core(params, callbacks);
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.map_generation = 1;
  core.costmap_generation = 1;
  core.local_costmap_generation = 0;

  core.try_send_next_goal();
  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_EQ(core.current_dispatch_id, 1);

  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core.goal_response_callback(core.current_dispatch_id, fake_handle, true, "");
  core.get_result_callback(
    core.current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_SUCCEEDED,
    0,
    "");

  EXPECT_TRUE(core.awaiting_map_refresh);
  EXPECT_TRUE(core.post_goal_settle_active);

  core.costmapCallback(OccupancyGrid2d(costmap_msg));
  EXPECT_EQ(dispatch_calls, 1);

  core.processPendingMapUpdate();
  EXPECT_EQ(dispatch_calls, 1);

  core.processPendingMapUpdate();
  EXPECT_EQ(dispatch_calls, 1);
}

TEST(PreemptionFlowTests, GoalSucceededRedispatchesImmediatelyWhenPostGoalSettleDisabled)
{
  FrontierExplorerCoreParams params;
  params.post_goal_settle_enabled = false;
  params.post_goal_min_settle = 99.0;
  params.return_to_start_on_complete = false;

  int64_t now_ns = 1'000'000'000;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = [&now_ns]() {
      now_ns += 100'000'000;
      return now_ns;
    };
  callbacks.get_current_pose = []() {
      return std::optional<geometry_msgs::msg::Pose>(make_pose(1.0, 1.0));
    };
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};
  callbacks.wait_for_action_server = [](double) {return true;};

  int dispatch_calls = 0;
  callbacks.dispatch_goal_request = [&dispatch_calls](const GoalDispatchRequest &) {
      dispatch_calls += 1;
    };
  callbacks.frontier_search = [](
    const geometry_msgs::msg::Pose &,
    const OccupancyGrid2d &,
    const OccupancyGrid2d &,
    const std::optional<OccupancyGrid2d> &,
    double,
    bool)
    {
      FrontierSearchResult result;
      result.frontiers = {FrontierCandidate{{2.0, 2.0}, {2.0, 2.0}, 10}};
      result.robot_map_cell = {1, 1};
      return result;
    };

  FrontierExplorerCore core(params, callbacks);
  auto map_msg = build_grid(20, 20, 0);
  auto costmap_msg = build_grid(20, 20, 0);
  core.map = OccupancyGrid2d(map_msg);
  core.costmap = OccupancyGrid2d(costmap_msg);
  core.map_generation = 1;
  core.costmap_generation = 1;
  core.local_costmap_generation = 0;

  core.try_send_next_goal();
  ASSERT_EQ(dispatch_calls, 1);
  ASSERT_EQ(core.current_dispatch_id, 1);

  auto fake_handle = std::make_shared<FakeGoalHandle>();
  core.goal_response_callback(core.current_dispatch_id, fake_handle, true, "");
  core.get_result_callback(
    core.current_dispatch_id,
    action_msgs::msg::GoalStatus::STATUS_SUCCEEDED,
    0,
    "");

  EXPECT_FALSE(core.awaiting_map_refresh);
  EXPECT_FALSE(core.post_goal_settle_active);
  EXPECT_EQ(dispatch_calls, 2);
}

}  // namespace
}  // namespace frontier_exploration_ros2
