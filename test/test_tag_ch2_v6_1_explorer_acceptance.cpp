#include <gtest/gtest.h>
#include <algorithm>
#include <cstdlib>

#include <action_msgs/msg/goal_status.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"
#include "frontier_exploration_ros2/frontier_selection_policy.hpp"

namespace frontier_exploration_ros2
{
namespace
{
using ResultMsg = msg::TagCh2DecisionResult;
using BatchMsg = msg::TagCh2FrontierBatch;

geometry_msgs::msg::Pose make_pose(double x, double y, double yaw = 0.0)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.w = std::cos(yaw * 0.5);
  p.orientation.z = std::sin(yaw * 0.5);
  return p;
}

nav_msgs::msg::OccupancyGrid make_grid(int width, int height, int8_t value)
{
  nav_msgs::msg::OccupancyGrid g;
  g.header.frame_id = "map";
  g.header.stamp.sec = 1;
  g.info.width = static_cast<uint32_t>(width);
  g.info.height = static_cast<uint32_t>(height);
  g.info.resolution = 1.0;
  g.info.origin.orientation.w = 1.0;
  g.data.assign(static_cast<std::size_t>(width * height), value);
  return g;
}

class FakeGoalHandle : public GoalHandleInterface
{
public:
  void cancel_goal_async(
    std::function<void(bool, const std::string &)> callback) override
  {
    ++cancel_calls;
    pending_cancel = std::move(callback);
  }
  int cancel_calls{0};
  std::function<void(bool, const std::string &)> pending_cancel;
};

struct ExplorerHarness
{
  int64_t steady_ns{1'000'000'000};
  int64_t ros_ns{1'000'000'000};
  geometry_msgs::msg::Pose pose{make_pose(5.0, 5.0)};
  std::vector<GoalDispatchRequest> dispatches;
  std::vector<std::uint64_t> decision_ids;
  std::vector<FrontierSequence> requested_sequences;
  std::optional<BatchMsg> latest_batch;
  std::vector<std::uint32_t> expected_source_indices;
  std::vector<std::pair<std::uint8_t, std::string>> cancels;
  bool recovery_timer_scheduled{false};
  bool recovery_timer_cancelled{false};
  bool batch_invalidated{false};
  bool exploration_completed{false};
  std::vector<std::string> warnings;
  std::function<FrontierSearchResult(const geometry_msgs::msg::Pose &)> custom_search;
  std::unique_ptr<FrontierExplorerCore> core;

  explicit ExplorerHarness(
    const std::string & strategy = "FULL_PLANCOST_DA_DIRECTION_V1",
    const std::string & mode = "tag_ch2_refinement",
    bool baseline_fallback_enabled = false,
    std::size_t max_refresh_failures = 6U,
    double max_refresh_wall_s = 8.0)
  {
    FrontierExplorerCoreParams params;
    params.tag_ch2_decision_mode = mode;
    params.tag_ch2_selection_strategy = strategy;
    params.tag_ch2_baseline_fallback_enabled = baseline_fallback_enabled;
    params.tag_ch2_candidate_export_enabled = true;
    params.tag_ch2_candidate_export_session_id = "exp-v6-1";
    params.tag_ch2_input_refresh_max_consecutive_failures = max_refresh_failures;
    params.tag_ch2_input_refresh_max_wall_time_s = max_refresh_wall_s;
    params.frontier_map_optimization_enabled = false;
    params.frontier_selection_min_distance = 0.0;
    params.post_goal_settle_enabled = false;
    params.return_to_start_on_complete = false;
    params.escape_enabled = false;

    FrontierExplorerCoreCallbacks cb;
    cb.now_ns = [this]() {return ros_ns;};
    cb.steady_now_ns = [this]() {return steady_ns;};
    cb.get_current_pose = [this]() {return std::optional<geometry_msgs::msg::Pose>{pose};};
    cb.wait_for_action_server = [](double) {return true;};
    cb.dispatch_goal_request = [this](const GoalDispatchRequest & req) {
        dispatches.push_back(req);
      };
    cb.publish_frontier_markers = [](const FrontierSequence &) {};
    cb.publish_selected_frontier_pose = [](const geometry_msgs::msg::PoseStamped &) {};
    cb.publish_optimized_map = [](const nav_msgs::msg::OccupancyGrid &) {};
    cb.publish_candidate_batch = [this](const FrontierDecisionBatchObservation & obs) {
        BatchMsg msg;
        msg.header.frame_id = "map";
        msg.session_id = obs.session_id;
        msg.batch_id = obs.batch_id;
        for (const auto & item : obs.candidates) {
          msg::TagCh2FrontierCandidate c;
          c.source_index = static_cast<std::uint32_t>(item.source_index);
          c.pre_suppression_source_index = item.pre_suppression_source_index;
          c.center_cell_x = item.candidate.center_cell.first;
          c.center_cell_y = item.candidate.center_cell.second;
          c.has_goal_point = item.candidate.goal_point.has_value();
          if (item.candidate.goal_point) {
            c.goal_point.x = item.candidate.goal_point->first;
            c.goal_point.y = item.candidate.goal_point->second;
          }
          msg.candidates.push_back(c);
        }
        latest_batch = std::move(msg);
      };
    cb.request_tag_ch2_decision = [this](
      std::uint64_t decision_id, const geometry_msgs::msg::Pose &, const FrontierSequence & seq) {
        decision_ids.push_back(decision_id);
        requested_sequences.push_back(seq);
        expected_source_indices.clear();
        if (latest_batch) {
          for (const auto & f : seq) {
            for (const auto & c : latest_batch->candidates) {
              if (c.center_cell_x == f.center_cell.first &&
                c.center_cell_y == f.center_cell.second)
              {
                expected_source_indices.push_back(c.source_index);
                break;
              }
            }
          }
        }
        return true;
      };
    cb.publish_tag_ch2_decision_cancel = [this](std::uint8_t r, const std::string & detail) {
        cancels.emplace_back(r, detail);
      };
    cb.schedule_tag_ch2_recovery_timer = [this](std::chrono::milliseconds) {
        recovery_timer_scheduled = true;
      };
    cb.cancel_tag_ch2_recovery_timer = [this]() {
        recovery_timer_cancelled = true;
      };
    cb.invalidate_tag_ch2_exported_batch = [this]() {
        latest_batch.reset();
        expected_source_indices.clear();
        batch_invalidated = true;
      };
    cb.on_exploration_complete = [this]() {exploration_completed = true;};
    cb.log_debug = [](const std::string &) {};
    cb.log_info = [](const std::string &) {};
    cb.log_warn = [this](const std::string & w) {warnings.push_back(w);};
    cb.log_error = [this](const std::string & w) {warnings.push_back(w);};

    if (mode == "tag_ch2_refinement") {
      params.tag_ch2_selection_policy =
        std::make_shared<TagCh2SelectionPolicy>(cb.request_tag_ch2_decision);
    } else {
      params.selection_policy = std::make_shared<NativeMrtspPolicy>(
        [this](const FrontierSequence & frontiers, const geometry_msgs::msg::Pose & p) {
          return core->build_mrtsp_frontier_sequence(frontiers, p);
        });
    }

    core = std::make_unique<FrontierExplorerCore>(params, cb);
    auto map = make_grid(14, 14, -1);
    for (int y = 3; y <= 9; ++y) {
      for (int x = 3; x <= 9; ++x) {map.data[static_cast<std::size_t>(y * 14 + x)] = 0;}
    }
    const auto costs = make_grid(14, 14, 0);
    core->map = OccupancyGrid2d(map);
    core->decision_map = OccupancyGrid2d(map);
    core->costmap = OccupancyGrid2d(costs);
    core->local_costmap = OccupancyGrid2d(costs);
  }

  void set_custom_search(
    std::function<FrontierSearchResult(const geometry_msgs::msg::Pose &)> fn)
  {
    custom_search = std::move(fn);
    core->callbacks.frontier_search = [this](
      const geometry_msgs::msg::Pose & p, const OccupancyGrid2d &,
      const OccupancyGrid2d &, const std::optional<OccupancyGrid2d> &,
      double, bool) {
        return custom_search(p);
      };
  }

  ResultMsg make_ok_result(std::size_t seq_idx = 0U) const
  {
    ResultMsg m;
    assert(latest_batch.has_value());
    assert(seq_idx < expected_source_indices.size());
    const auto src_idx = expected_source_indices[seq_idx];
    const auto & cand = latest_batch->candidates.at(src_idx);
    m.session_id = latest_batch->session_id;
    m.batch_id = latest_batch->batch_id;
    m.decision_id = decision_ids.back();
    m.status = ResultMsg::STATUS_ONLINE_SELECTED;
    m.full_plancost_status = ResultMsg::FULL_STATUS_DECISION_SELECTED;
    m.query_cleanup_confirmed = true;
    m.selected_sequence_index = static_cast<std::uint32_t>(seq_idx);
    m.selected_source_index = src_idx;
    m.selected_goal.header.frame_id = "map";
    m.selected_goal.pose.position = cand.goal_point;
    m.selected_goal.pose.orientation.w = 1.0;
    m.reason = "DECISION_SELECTED:FULL_MATRIX_RESOLVED_AND_EXACT_K_SELECTED";
    return m;
  }

  void deliver(const ResultMsg & m)
  {
    core->handle_tag_ch2_decision_result(m, latest_batch, expected_source_indices, false);
  }

  void fire_recovery_timer()
  {
    recovery_timer_scheduled = false;
    if (core->exploration_enabled) {
      core->set_tag_ch2_recovery_waiting(false);
      core->try_send_next_goal();
    }
  }
};

TEST(TagCh2V61ExplorerAcceptance, V624ActiveClockAndSafety)
{
  for (const auto & mode : {"FULL_PLANCOST_DP_V1", "FULL_PLANCOST_DA_V1",
      "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"}) {
    for (const std::string scenario : {"clear", "occupied", "unknown", "bad_tf", "no_tf",
        "timeout", "rollback", "big_lead", "stale", "invalid", "jump", "global"}) {
      SCOPED_TRACE(std::string(mode) + "/" + scenario);
      ExplorerHarness h(mode);
      auto & core = *h.core;
      core.params.goal_skip_on_blocked_goal = true;
      core.params.occ_threshold = 65;
      core.try_send_next_goal();
      const auto answer = h.make_ok_result();
      h.deliver(answer);
      ASSERT_EQ(h.dispatches.size(), 1U);
      const int id = h.dispatches.front().dispatch_id;
      auto gh = std::make_shared<FakeGoalHandle>();
      core.goal_response_callback(id, gh, true, "");
      auto grid = make_grid(14, 14, scenario == "occupied" ? 65 : scenario == "unknown" ? -1 : 64);
      grid.header.frame_id = "odom";
      grid.header.stamp.sec = 64;
      grid.header.stamp.nanosec = scenario == "big_lead" ? 80000001 : 80000000;
      if (scenario == "invalid") {grid.header.stamp.nanosec = 1000000000U;}
      if (scenario == "global") {core.costmap = OccupancyGrid2d(make_grid(14, 14, -1));}
      int reads = 0;
      int lookups = 0;
      std::string logs;
      core.callbacks.log_info = [&](const std::string & s) {logs += s + "\n";};
      core.callbacks.now_ns = [&]() -> int64_t {
          ++reads;
          if (scenario == "stale") {return 66000000000LL;}
          if (reads <= 2 || scenario == "timeout") {return 64070000000LL;}
          if (scenario == "rollback") {return 64060000000LL;}
          if (scenario == "jump") {return 66000000000LL;}
          return 64080000000LL;
        };
      core.callbacks.lookup_grid_tf = [&](auto &, auto &, int64_t stamp)
        -> std::optional<geometry_msgs::msg::TransformStamped> {
          ++lookups;
          EXPECT_EQ(stamp, 64080000000LL);
          EXPECT_GE(reads, 3);
          if (scenario == "no_tf") {return std::nullopt;}
          geometry_msgs::msg::TransformStamped tf;
          tf.header = grid.header;
          tf.child_frame_id = "map";
          tf.transform.rotation.w = 1;
          if (scenario == "bad_tf") {++tf.header.stamp.nanosec;}
          return tf;
        };
      core.localCostmapCallback(OccupancyGrid2d(grid));
      EXPECT_EQ(h.decision_ids.size(), 1U);
      const bool immediate = scenario == "invalid" || scenario == "big_lead" || scenario == "stale";
      EXPECT_EQ(logs.find("initial_now_ns=") == std::string::npos, immediate) << logs;
      EXPECT_EQ(lookups, immediate || scenario == "timeout" || scenario == "rollback" ||
        scenario == "jump" ? 0 : 1);
      if (scenario == "clear") {
        EXPECT_EQ(gh->cancel_calls, 0);
        EXPECT_NE(logs.find("result=PASS"), std::string::npos) << logs;
        EXPECT_EQ(core.goal_state, GoalLifecycleState::ACTIVE);
        continue;
      }
      const std::string reason =
        scenario == "timeout" ? "LOCAL_GRID_SYNC_TIMEOUT" :
        scenario == "rollback" ? "LOCAL_GRID_CLOCK_ROLLBACK" :
        scenario == "occupied" ? "Current frontier target is blocked in local costmap (cost=65)" :
        scenario == "unknown" ? "LOCAL_COST_UNKNOWN_OR_INVALID" :
        scenario == "bad_tf" ? "LOCAL_TF_INVALID" :
        scenario == "no_tf" ? "LOCAL_TF_UNAVAILABLE" :
        scenario == "global" ? "GLOBAL_COST_UNVERIFIED" : "LOCAL_GRID_STALE_OR_FUTURE";
      ASSERT_EQ(gh->cancel_calls, 1) << logs;
      EXPECT_NE(logs.find("cancel_reason=" + reason), std::string::npos) << logs;
      gh->pending_cancel(true, "");
      core.try_send_next_goal();
      EXPECT_EQ(h.decision_ids.size(), 1U);
      EXPECT_FALSE(core.ready_for_shutdown());
    }
  }
}

TEST(TagCh2V61ExplorerAcceptance, V624RecordedLeads)
{
  for (const int64_t stamp : {329560000000LL, 64080000000LL, 137280000000LL}) {
    ExplorerHarness h;
    auto & core = *h.core;
    core.params.goal_skip_on_blocked_goal = true;
    core.params.occ_threshold = 65;
    core.try_send_next_goal();
    h.deliver(h.make_ok_result());
    ASSERT_EQ(h.dispatches.size(), 1U);
    const int id = h.dispatches.front().dispatch_id;
    auto gh = std::make_shared<FakeGoalHandle>();
    core.goal_response_callback(id, gh, true, "");
    auto grid = make_grid(14, 14, 0);
    grid.header.stamp.sec = stamp / 1000000000;
    grid.header.stamp.nanosec = stamp % 1000000000;
    h.ros_ns = stamp - 10000000;
    core.callbacks.now_ns = [&]() {
        const auto current = h.ros_ns;
        h.ros_ns = stamp;
        return current;
      };
    core.localCostmapCallback(OccupancyGrid2d(grid));
    core.try_send_next_goal();
    ASSERT_EQ(gh->cancel_calls, 0);
    EXPECT_EQ(core.goal_state, GoalLifecycleState::ACTIVE);
    EXPECT_EQ(h.decision_ids.size(), 1U);
    std::fill(grid.data.begin(), grid.data.end(), 65);
    core.localCostmapCallback(OccupancyGrid2d(grid));
    core.localCostmapCallback(OccupancyGrid2d(grid));
    ASSERT_EQ(gh->cancel_calls, 1);
    gh->pending_cancel(true, "");
    core.try_send_next_goal();
    EXPECT_EQ(h.decision_ids.size(), 1U);
    EXPECT_EQ(h.dispatches.size(), 1U);
    EXPECT_FALSE(core.ready_for_shutdown());
  }
}

TEST(TagCh2V61ExplorerAcceptance, V624FutureAtDispatchStillRejected)
{
  ExplorerHarness h;
  h.core->try_send_next_goal();
  auto answer = h.make_ok_result();
  auto grid = make_grid(14, 14, 0);
  grid.header.stamp.nanosec = 10000000;
  h.core->local_costmap = OccupancyGrid2d(grid);
  const auto & p = answer.selected_goal.pose.position;
  for (const auto * phase : {"selected", "dispatch", "frontier", "active"}) {
    EXPECT_EQ(h.core->endpoint_cost_status({p.x, p.y}, phase),
      std::optional<std::string>("LOCAL_GRID_STALE_OR_FUTURE"));
  }
  h.deliver(answer);
  EXPECT_TRUE(h.dispatches.empty());
}

TEST(TagCh2V61ExplorerAcceptance, V639CapacityAndExpiry)
{
  NoProgressMemory m;
  m.remember({0, 0}, 0);
  EXPECT_TRUE(m.contains({0.05, 0}, 1));
  EXPECT_FALSE(m.contains({0.0501, 0}, 1));
  m.remember({0.01, 0}, 100);
  EXPECT_TRUE(m.contains({0, 0}, 15'000'000'000LL));
  EXPECT_FALSE(m.contains({0, 0}, 15'000'000'100LL));
  for (int i = 0; i < 5; ++i) {m.remember({double(i), 1}, i);}
  EXPECT_FALSE(m.contains({0, 1}, 5));
  for (int i = 1; i < 5; ++i) {EXPECT_TRUE(m.contains({double(i), 1}, 5));}
  m.clear();
  EXPECT_FALSE(m.contains({4, 1}, 6));
}

static FrontierSearchResult v639_search(bool alternate)
{
  FrontierSearchResult sr;
  for (int x = 7; x <= (alternate ? 8 : 7); ++x) {
    FrontierCandidate c{{double(x), 5.0}, {double(x), 5.0}, 8};
    c.center_cell = {x, 5};
    sr.frontiers.push_back(c);
  }
  return sr;
}

TEST(TagCh2V61ExplorerAcceptance, V639TerminalAndRelease)
{
  for (const std::string scenario : {"expiry", "new_session", "alternate", "lost", "unknown",
    "aborted", "success", "normal", "rejected", "stale"})
  {
    SCOPED_TRACE(scenario);
    ExplorerHarness h;
    h.set_custom_search([&](const auto &) {return v639_search(scenario == "alternate");});
    auto & c = *h.core;
    c.try_send_next_goal();
    ASSERT_EQ(h.decision_ids.size(), 1U);
    h.deliver(h.make_ok_result());
    ASSERT_EQ(h.dispatches.size(), 1U);
    int id = h.dispatches[0].dispatch_id;
    auto gh = std::make_shared<FakeGoalHandle>();
    c.goal_response_callback(id, gh, true, "");
    const auto & p = h.dispatches[0].goal_pose.pose.position;
    const auto key = std::make_pair(p.x, p.y);
    if (scenario == "normal") {
      c.request_active_goal_cancel("ordinary preemption");
    } else {
      for (int k = 0; k <= 40; ++k) {
        h.ros_ns += 500'000'000;
        c.feedback_callback(3.0, id, {h.ros_ns, 1, 2, 0, 0});
      }
    }
    ASSERT_EQ(gh->cancel_calls, 1);
    gh->pending_cancel(scenario != "rejected", "");
    EXPECT_FALSE(c.no_progress_memory_.contains(key, h.ros_ns));
    c.get_result_callback(scenario == "stale" ? id-1 : id,
      scenario == "aborted" ? 6 : scenario == "success" ? 4 : scenario == "unknown" ? 0 : 5,
      0, "", scenario == "lost" ? "lost" : "");
    const bool remember = scenario == "expiry" || scenario == "new_session" || scenario == "alternate";
    ASSERT_EQ(c.no_progress_memory_.contains(key, h.ros_ns), remember);
    if (!remember) {continue;}
    if (scenario == "alternate") {
      ASSERT_EQ(h.decision_ids.size(), 2U);
      ASSERT_EQ(h.expected_source_indices.size(), 1U);
      EXPECT_EQ(h.expected_source_indices.front(), 0U);
      ASSERT_EQ(h.latest_batch->candidates.size(), 1U);
      EXPECT_EQ(h.latest_batch->candidates.front().pre_suppression_source_index, 1U);
      auto grid = make_grid(14, 14, 0);
      grid.header.stamp.sec = h.ros_ns / 1000000000;
      grid.header.stamp.nanosec = h.ros_ns % 1000000000;
      c.local_costmap = OccupancyGrid2d(grid);
      h.deliver(h.make_ok_result());
      ASSERT_EQ(h.dispatches.size(), 2U);
      EXPECT_DOUBLE_EQ(h.dispatches.back().goal_pose.pose.position.x, 8.0);
      continue;
    }
    EXPECT_FALSE(h.exploration_completed);
    ASSERT_EQ(h.decision_ids.size(), 1U);
    if (scenario == "new_session") {
      c.stop_exploration_session("test");
      c.start_exploration_session();
      EXPECT_FALSE(c.no_progress_memory_.contains(key, h.ros_ns));
      continue;
    }
    h.steady_ns += 25'000'000'000LL;
    h.ros_ns += 14'999'999'999LL;
    c.try_send_next_goal();
    EXPECT_FALSE(h.exploration_completed);
    EXPECT_TRUE(c.exploration_enabled);
    EXPECT_EQ(h.decision_ids.size(), 1U);
    ++h.ros_ns;
    c.try_send_next_goal();
    EXPECT_EQ(h.decision_ids.size(), 2U);
    EXPECT_FALSE(h.exploration_completed);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V621CancelBoundary)
{
  for (int branch : {0, 1, 2}) {
    ExplorerHarness h;
    // The continuation requires an eligible replacement. V639TerminalAndRelease covers a singleton.
    h.set_custom_search([](const auto &) {return v639_search(true);});
    h.core->try_send_next_goal();
    const auto first = h.make_ok_result();
    h.deliver(first);
    ASSERT_EQ(h.dispatches.size(), 1U);
    const int id = h.dispatches.front().dispatch_id;
    auto gh = std::make_shared<FakeGoalHandle>();
    h.core->goal_response_callback(id, gh, true, "");
    auto feed = [&](int k) {
        h.ros_ns += 500000000;
        h.core->feedback_callback(3.0, k, {h.ros_ns, 1, 2, 0, 0});
      };
    for (int k = 0; k < 50; ++k) {feed(id - 1);}
    for (int k = 0; k < 40; ++k) {feed(id);}
    EXPECT_EQ(gh->cancel_calls, 0);
    feed(id);
    ASSERT_EQ(gh->cancel_calls, 1);
    gh->pending_cancel(branch != 1, "");
    for (int k = 0; k < 60; ++k) {feed(id);}
    h.core->try_send_next_goal();
    EXPECT_EQ(gh->cancel_calls, 1);
    ASSERT_EQ(h.decision_ids.size(), 1U);
    if (branch == 1) {continue;}
    if (branch == 2) {
      h.core->get_result_callback(id, 0, 0, "", "lost");
      h.core->try_send_next_goal();
      EXPECT_EQ(h.decision_ids.size(), 1U);
      continue;
    }
    h.core->get_result_callback(id, action_msgs::msg::GoalStatus::STATUS_CANCELED, 0, "");
    ASSERT_EQ(h.decision_ids.size(), 2U);
    ASSERT_GT(h.latest_batch->batch_id, first.batch_id);
    auto fresh = make_grid(14, 14, 0);
    fresh.header.stamp.sec = h.ros_ns / 1000000000;
    fresh.header.stamp.nanosec = h.ros_ns % 1000000000;
    h.core->local_costmap = OccupancyGrid2d(fresh);
    h.deliver(first);
    EXPECT_EQ(h.dispatches.size(), 1U);
    h.deliver(h.make_ok_result());
    ASSERT_EQ(h.dispatches.size(), 2U);
    EXPECT_EQ(h.dispatches[0].tag_ch2_navigation_opportunity_id,
      h.dispatches[1].tag_ch2_navigation_opportunity_id);
    EXPECT_GT(h.dispatches[1].tag_ch2_decision_attempt_index,
      h.dispatches[0].tag_ch2_decision_attempt_index);
    auto next = std::make_shared<FakeGoalHandle>();
    h.core->goal_response_callback(h.dispatches.back().dispatch_id, next, true, "");
    feed(h.dispatches.back().dispatch_id);
    EXPECT_EQ(next->cancel_calls, 0);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V621RecoveryGrace)
{
  NavigationProgress p;
  for (int k = 0; k <= 70; ++k) {
    int64_t t = 1000000000LL + k * 500000000LL;
    EXPECT_EQ(p.update(t, 3, {t, 1, 2, 0, k < 40 ? 0 : k - 39}), k == 50);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V621Continuity)
{
  for (int mode = 0; mode < 9; ++mode) {
    NavigationProgress p;
    for (int k = 1; k <= 100; ++k) {
      int64_t t = k * 500000000LL;
      NavigationProgress::Sample s{t, 0, 0, 0, 0};
      double d = k == 1 ? 0 : 12;
      if (mode == 0) {s.x = 0.1 * k;}
      if (mode == 1) {s.yaw = 0.04 * k;}
      if (mode == 2) {s.recoveries = k / 25; s.yaw = (k / 25) * 0.5;}
      if (mode == 3) {s.stamp -= 600000000;}
      if (mode == 4) {d = 0;}
      if (mode == 5) {d = 12 - 0.05 * k;}
      if (mode == 6 && k % 10 == 0) {d = NAN;}
      if (mode == 7 && k % 12 < 4) {continue;}
      if (mode == 8) {s.stamp = 0;}
      ASSERT_FALSE(p.update(t, d, s)) << mode;
    }
  }
}

TEST(TagCh2V61ExplorerAcceptance, V618BPreemptionAndFinalBoundary)
{
  ExplorerHarness h;
  h.core->params.goal_skip_on_blocked_goal = true;
  h.core->try_send_next_goal();
  ASSERT_EQ(h.decision_ids.size(), 1U);
  const auto first = h.make_ok_result();
  h.deliver(first);
  ASSERT_EQ(h.dispatches.size(), 1U);
  auto handle = std::make_shared<FakeGoalHandle>();
  h.core->goal_response_callback(h.dispatches.front().dispatch_id, handle, true, "");
  const auto & pos = first.selected_goal.pose.position;
  const auto [x, y] = h.core->costmap->worldToMap(pos.x, pos.y);
  auto costs = make_grid(14, 14, 0);
  costs.data.at(y * 14 + x) = -1;
  h.core->costmap = OccupancyGrid2d(costs);
  h.core->pending_costmap_search_input_update = true;
  h.core->consider_preempt_active_goal("map");
  ASSERT_TRUE(h.latest_batch);
  ASSERT_GT(h.latest_batch->batch_id, first.batch_id);
  ASSERT_FALSE(h.latest_batch->candidates.empty());
  for (const auto & c : h.latest_batch->candidates) {EXPECT_NE(c.goal_point, pos);}
  EXPECT_EQ(h.dispatches.size(), 1U);

  ExplorerHarness late;
  late.core->try_send_next_goal();
  ASSERT_EQ(late.decision_ids.size(), 1U);
  auto answer = late.make_ok_result();
  late.core->callbacks.wait_for_action_server = [&](double) {
      late.core->costmap = OccupancyGrid2d(costs);
      return true;
    };
  late.deliver(answer);
  EXPECT_TRUE(late.dispatches.empty());
  late.core->try_send_next_goal();
  ASSERT_EQ(late.decision_ids.size(), 2U);
  EXPECT_NE(late.make_ok_result().selected_goal.pose.position, answer.selected_goal.pose.position);
}

TEST(TagCh2V61ExplorerAcceptance, V618BEscapeAndCache)
{
  ExplorerHarness h;
  h.core->params.escape_enabled = true;
  h.core->params.frontier_candidate_min_goal_distance_m = 0.8;
  auto production = h.core->callbacks.frontier_search;
  int calls = 0;
  h.core->callbacks.frontier_search = [&](const auto & pose, const auto & grid, const auto & costs,
      const auto & local, double distance, bool robot) {
      ++calls;
      if (distance > 0) {return FrontierSearchResult{};}
      return production(pose, grid, costs, local, distance, robot);
    };
  h.core->costmapCallback(OccupancyGrid2d(make_grid(14, 14, -1)));
  EXPECT_EQ(calls, 2);
  EXPECT_FALSE(h.exploration_completed);
  EXPECT_TRUE(h.decision_ids.empty());
  EXPECT_TRUE(h.dispatches.empty());
  h.core->costmapCallback(OccupancyGrid2d(make_grid(14, 14, 0)));
  ASSERT_EQ(h.decision_ids.size(), 1U);
  auto msg = h.make_ok_result();
  auto raw = h.core->map->map();
  auto p = msg.selected_goal.pose.position;
  const auto [col, row] = h.core->map->worldToMap(p.x, p.y);
  raw.data.at(row * 14 + col) = -1;
  h.core->ingestRawMapUpdate(OccupancyGrid2d(raw));
  h.deliver(msg);
  EXPECT_TRUE(h.dispatches.empty());
  h.core->try_send_next_goal();
  ASSERT_EQ(h.decision_ids.size(), 2U);
  EXPECT_NE(h.make_ok_result().selected_goal.pose.position, p);
}

TEST(TagCh2V61ExplorerAcceptance, V618BKnownGoalAndLiveInvalidation)
{
  for (const auto * mode : {"FULL_PLANCOST_DP_V1", "FULL_PLANCOST_DA_V1",
      "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"}) {
    ExplorerHarness h(mode);
    h.core->params.occ_threshold = 65;
    h.core->params.frontier_map_optimization_enabled = true;
    h.core->params.frontier_candidate_min_goal_distance_m = 0.8;
    auto costs = make_grid(14, 14, 64);
    h.core->costmapCallback(OccupancyGrid2d(costs));
    ASSERT_EQ(h.decision_ids.size(), 1U);
    auto original = h.make_ok_result();
    auto old = original.selected_goal.pose.position;
    const auto old_cell = h.core->map->worldToMap(old.x, old.y);
    EXPECT_EQ(h.core->map->getCost(old_cell.first, old_cell.second), 0);
    costs.data.at(old_cell.second * 14 + old_cell.first) = -1;
    h.core->costmapCallback(OccupancyGrid2d(costs));
    h.deliver(original);
    EXPECT_TRUE(h.dispatches.empty());
    h.core->try_send_next_goal();
    ASSERT_EQ(h.decision_ids.size(), 2U);
    auto replacement = h.make_ok_result();
    EXPECT_NE(replacement.batch_id, original.batch_id);
    EXPECT_NE(replacement.selected_goal.pose.position, old);
    EXPECT_EQ(h.requested_sequences[0][0].center_cell, h.requested_sequences[1][0].center_cell);
    h.deliver(original);
    ASSERT_TRUE(h.dispatches.empty());
    h.deliver(replacement);
    ASSERT_EQ(h.dispatches.size(), 1U);
    EXPECT_EQ(h.dispatches[0].goal_pose.pose.position, replacement.selected_goal.pose.position);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V618BNoEligibleGoalIsNotCompletion)
{
  ExplorerHarness h;
  h.core->params.escape_enabled = true;
  h.core->params.frontier_candidate_min_goal_distance_m = 0.8;
  auto costs = make_grid(14, 14, -1);
  h.core->costmapCallback(OccupancyGrid2d(costs));
  EXPECT_TRUE(h.decision_ids.empty());
  EXPECT_FALSE(h.exploration_completed);
  EXPECT_TRUE(h.dispatches.empty());
  const auto hits = h.core->frontier_snapshot_cache_hits;
  h.core->try_send_next_goal();
  EXPECT_GT(h.core->frontier_snapshot_cache_hits, hits);
  costs.data[0] = 0;
  h.steady_ns += 19'999'999'999LL;
  h.core->costmapCallback(OccupancyGrid2d(costs));
  ASSERT_TRUE(h.core->exploration_enabled);
  ++h.steady_ns;
  h.core->try_send_next_goal();
  EXPECT_FALSE(h.core->exploration_enabled);
  EXPECT_TRUE(h.decision_ids.empty());
  EXPECT_FALSE(h.exploration_completed);
  EXPECT_TRUE(h.dispatches.empty());
  EXPECT_TRUE(std::any_of(h.warnings.begin(), h.warnings.end(), [](const auto & msg) {
      return msg.find("EXPLORATION_RECOVERY_EXHAUSTED:NO_VERIFIED_ENDPOINT") != std::string::npos;
    }));
  h.core->start_exploration_session();
  EXPECT_FALSE(h.core->all_blocked_since_ns_);
  EXPECT_FALSE(h.core->endpoint_raw_map_);
}

TEST(TagCh2V61ExplorerAcceptance, V618BProjectionAndRawPair)
{
  ExplorerHarness h;
  auto cost = make_grid(14, 14, -1);
  h.core->costmapCallback(OccupancyGrid2d(cost));
  ASSERT_TRUE(h.decision_ids.empty());
  auto options = h.core->frontier_search_options();
  options.occ_threshold = 65;
  ASSERT_TRUE(options.raw_map.has_value());
  auto search = [&]() {
      return get_frontier(h.pose, *h.core->decision_map, OccupancyGrid2d(cost),
        std::nullopt, 0.8, true, options);
    };
  cost = make_grid(14, 14, 0);
  auto ok = search();
  ASSERT_FALSE(ok.frontiers.empty());
  const auto pos = ok.frontiers.front().goal_point.value();
  cost.info.origin.position.x = -1;
  auto cell = OccupancyGrid2d(cost).worldToMap(pos.first, pos.second);
  cost.data.at(cell.second * 14 + cell.first) = 65;
  auto shifted = search();
  ASSERT_FALSE(shifted.frontiers.empty());
  for (const auto & f : shifted.frontiers) {EXPECT_NE(f.goal_point.value(), pos);}
  cost.info.origin.position.x = 20;
  EXPECT_TRUE(search().eligibility.invalid_input);
  cost.info.origin.position.x = 0;
  cost.info.origin.orientation.w = 0;
  cost.info.origin.orientation.z = 1;
  EXPECT_TRUE(search().eligibility.invalid_input);
  cost = make_grid(14, 14, 0);
  cost.header.frame_id = "odom";
  EXPECT_TRUE(search().eligibility.invalid_input);
  cost.header.frame_id = "map";
  auto raw = make_grid(14, 14, -1);
  options.raw_map = OccupancyGrid2d(raw);
  auto unknown = search();
  EXPECT_GT(unknown.eligibility.raw_rejections, 0U);
  EXPECT_TRUE(unknown.frontiers.empty());
  raw.header.stamp.sec++;
  options.raw_map = OccupancyGrid2d(raw);
  EXPECT_TRUE(search().eligibility.invalid_input);
  raw.header.stamp.sec--;
  raw.info.origin.position.x += 1;
  options.raw_map = OccupancyGrid2d(raw);
  EXPECT_TRUE(search().eligibility.invalid_input);
  options.require_known_endpoint = false;
  auto legacy = search();
  EXPECT_FALSE(legacy.frontiers.empty());
  h.core->costmapCallback(OccupancyGrid2d(cost));
  ASSERT_EQ(h.decision_ids.size(), 1U);
  h.deliver(h.make_ok_result());
  EXPECT_EQ(h.dispatches.size(), 1U);
}

TEST(TagCh2V61ExplorerAcceptance, V618BArchived87003Scheduler)
{
  const char * path = std::getenv("TAG_CH2_87003_FIXTURE");
  if (!path) {GTEST_SKIP() << "Use test/prepare_v618b_replay.py for the external archive";}
  std::string root = std::string(path) + "/";
  std::ifstream cases(root + "cases");
  for (int id = 5; id <= 10; ++id) {
    ExplorerHarness h;
    int i, w, height;
    double res, x, y;
    ASSERT_TRUE(cases >> i >> w >> height >> res >> x >> y >>
      h.pose.position.x >> h.pose.position.y);
    ASSERT_EQ(i, id);
    auto map = make_grid(w, height, 0);
    map.info.resolution = res;
    map.info.origin.position.x = x;
    map.info.origin.position.y = y;
    auto global = map;
    ASSERT_TRUE(std::ifstream(root + "occupancy", std::ios::binary).read(
        reinterpret_cast<char *>(map.data.data()), map.data.size()));
    ASSERT_TRUE(std::ifstream(root + std::to_string(i), std::ios::binary).read(
        reinterpret_cast<char *>(global.data.data()), global.data.size()));
    h.core->params.frontier_map_optimization_enabled = true;
    h.core->params.occ_threshold = 65;
    h.core->params.frontier_candidate_min_goal_distance_m = 0.8;
    h.core->ingestRawMapUpdate(OccupancyGrid2d(map));
    h.core->costmap = OccupancyGrid2d(global);
    h.core->try_send_next_goal();
    ASSERT_EQ(h.decision_ids.size(), 1U);
    ASSERT_EQ(h.requested_sequences.front().size(), 7U);
    ASSERT_TRUE(h.latest_batch);
    ASSERT_EQ(h.latest_batch->candidates.size(), 7U);
    for (int index = 0; index < 7; ++index) {
      int source, size;
      double cx, cy, ox, oy;
      ASSERT_TRUE(cases >> source >> size >> cx >> cy >> ox >> oy);
      const auto & f = h.requested_sequences.front().at(index);
      const auto & c = h.latest_batch->candidates.at(index);
      EXPECT_EQ(source, index);
      EXPECT_EQ(c.source_index, static_cast<unsigned>(index));
      EXPECT_EQ(size, f.size);
      EXPECT_NEAR(cx, f.centroid.first, 1e-9);
      EXPECT_NEAR(cy, f.centroid.second, 1e-9);
      const auto [gx, gy] = f.goal_point.value();
      EXPECT_DOUBLE_EQ(c.goal_point.x, gx);
      EXPECT_DOUBLE_EQ(c.goal_point.y, gy);
      EXPECT_GE(std::hypot(gx - h.pose.position.x, gy - h.pose.position.y), 0.8);
      EXPECT_LE(std::hypot(gx - ox, gy - oy), 0.071);
      EXPECT_EQ(world_point_cost(h.core->costmap, {ox, oy}).value(), -1);
      EXPECT_EQ(world_point_cost(h.core->map, {gx, gy}).value(), 0);
      const int value = world_point_cost(h.core->costmap, {gx, gy}).value();
      EXPECT_GE(value, 0);
      EXPECT_LT(value, 65);
      if (source == 2) {
        EXPECT_NEAR(gx, 4.1537487883424005, 1e-9);
        EXPECT_NEAR(gy, 4.755274371899025, 1e-9);
      }
    }
    h.deliver(h.make_ok_result(2));
    EXPECT_EQ(h.dispatches.size(), 1U);
  }
}

TEST(TagCh2V61ExplorerAcceptance, DispatchVetoWaitsUntilRecoveryDeadline)
{
  ExplorerHarness h;
  h.set_custom_search([](const geometry_msgs::msg::Pose &) {
      FrontierSearchResult sr;
      FrontierCandidate c{{8.0, 5.0}, {8.0, 5.0}, 8};
      c.center_cell = {8, 5};
      sr.frontiers.push_back(c);
      return sr;
    });
  int waits = 0;
  h.core->callbacks.wait_for_action_server = [&](double) {
      ++waits;
      h.core->local_costmap = OccupancyGrid2d(make_grid(14, 14, 97));
      return true;
    };
  h.core->try_send_next_goal();
  ASSERT_EQ(h.decision_ids.size(), 1U);
  h.deliver(h.make_ok_result());
  ASSERT_EQ(waits, 1);
  h.core->try_send_next_goal();
  h.steady_ns += 19'999'999'999LL;
  h.core->try_send_next_goal();
  EXPECT_TRUE(h.core->exploration_enabled);
  ++h.steady_ns;
  h.core->try_send_next_goal();
  EXPECT_FALSE(h.core->exploration_enabled);
  EXPECT_EQ(h.decision_ids.size(), 1U);
  EXPECT_TRUE(h.dispatches.empty());
  EXPECT_FALSE(h.exploration_completed);
}

TEST(TagCh2V61ExplorerAcceptance, FeedbackReselectsAndReleases)
{
  for (const auto * mode : {"FULL_PLANCOST_DP_V1", "FULL_PLANCOST_DA_V1",
      "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"}) {
    ExplorerHarness h(mode);
    h.set_custom_search([](const geometry_msgs::msg::Pose &) {
        FrontierSearchResult sr;
        for (int x : {7, 9}) {
          FrontierCandidate c{{double(x), 5.0}, {double(x), 5.0}, 8};
          c.center_cell = {x, 5};
          sr.frontiers.push_back(c);
        }
        return sr;
      });
    auto grid = make_grid(14, 14, 0);
    auto update = [&]() {
        grid.header.stamp.nanosec++;
        ++h.ros_ns;
        h.core->local_costmap = OccupancyGrid2d(grid);
        h.core->try_send_next_goal();
      };
    grid.data[77] = -1;
    update();
    ASSERT_EQ(h.decision_ids.size(), 1U);
    h.deliver(h.make_ok_result());
    ASSERT_TRUE(h.dispatches.empty());
    grid.data[77] = 97;
    update();
    ASSERT_EQ(h.requested_sequences.back().size(), 2U);
    ASSERT_EQ(h.decision_ids.size(), 2U);
    h.deliver(h.make_ok_result());
    grid.data[79] = 97;
    update();
    ASSERT_EQ(h.decision_ids.size(), 3U);
    ASSERT_EQ(h.requested_sequences.back().size(), 1U);
    ASSERT_EQ(h.latest_batch->candidates.size(), 1U);
    EXPECT_EQ(h.latest_batch->candidates.front().center_cell_x, 9);
    h.deliver(h.make_ok_result());
    for (int i = 0; i < 84; ++i) {update();}
    EXPECT_EQ(h.decision_ids.size(), 3U);
    EXPECT_FALSE(h.exploration_completed);
    EXPECT_TRUE(h.dispatches.empty());
    grid.data[77] = 0;
    update();
    ASSERT_EQ(h.decision_ids.size(), 4U);
    ASSERT_EQ(h.requested_sequences.back().size(), 1U);
    EXPECT_EQ(h.latest_batch->candidates.front().center_cell_x, 7);
    h.deliver(h.make_ok_result());
    EXPECT_EQ(h.dispatches.size(), 1U);
  }
}

TEST(TagCh2V61ExplorerAcceptance, D01_To_D14_IdentityAndTypedRouting)
{
  // D01: Normal result resolution & dispatch eligibility
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    ASSERT_EQ(h.decision_ids.size(), 1U);
    ASSERT_TRUE(h.latest_batch.has_value());
    h.deliver(h.make_ok_result(0U));
    ASSERT_EQ(h.dispatches.size(), 1U);
    EXPECT_EQ(h.dispatches.front().tag_ch2_decision_id, h.decision_ids.front());
    EXPECT_EQ(h.dispatches.front().tag_ch2_batch_id, h.latest_batch->batch_id);
  }

  // D02-D09: Stale decision_id, stale batch_id, wrong session_id, source_index mismatch,
  // sequence_index mismatch, endpoint mismatch, same index different target, frame mismatch
  auto expect_rejected = [](std::function<void(ExplorerHarness &, ResultMsg &)> corrupt,
      bool expect_still_waiting) {
      ExplorerHarness h;
      h.core->try_send_next_goal();
      ASSERT_EQ(h.decision_ids.size(), 1U);
      auto msg = h.make_ok_result(0U);
      corrupt(h, msg);
      h.deliver(msg);
      EXPECT_TRUE(h.dispatches.empty());
      EXPECT_EQ(h.core->tag_ch2_waiting_decision(), expect_still_waiting);
    };

  // D02: old decision_id
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.decision_id += 99U;}, true);
  // D03: old batch_id
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.batch_id += 99U;}, true);
  // D04: wrong session_id
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.session_id = "wrong-session";}, true);
  // D05: source_index mismatch
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.selected_source_index += 100U;}, false);
  // D06: sequence_index mismatch / out of range
  expect_rejected([](ExplorerHarness & h, ResultMsg & m) {
    m.selected_sequence_index = static_cast<std::uint32_t>(h.expected_source_indices.size() + 3U);
  }, false);
  // D07: candidate endpoint mismatch
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.selected_goal.pose.position.x += 5.0;}, false);
  // D08: same index pointing to different target in pending pool
  expect_rejected([](ExplorerHarness & h, ResultMsg &) {
    h.core->tag_ch2_pending_frontier_sequence_[0].center_cell.first += 50;
  }, false);
  // D09: frame_id mismatch
  expect_rejected([](ExplorerHarness &, ResultMsg & m) {m.selected_goal.header.frame_id = "odom";}, false);

  // D10: cancelled decision late result
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    const auto msg = h.make_ok_result(0U);
    h.core->cancel_tag_ch2_decision("TEST_CANCEL");
    h.deliver(msg);
    EXPECT_TRUE(h.dispatches.empty());
  }

  // D11 & D12: diagnostic reason text changed / misleading keywords ignored by typed branching
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    auto msg = h.make_ok_result(0U);
    msg.status = ResultMsg::STATUS_NO_VALID_DECISION;
    msg.full_plancost_status = ResultMsg::FULL_STATUS_PARTIAL_MATRIX_UNUSABLE;
    msg.reason = "DECISION_SELECTED:MAP_REBUILD_REQUIRED:ONLINE_SELECTED:SAFETY_BLOCKED";
    h.deliver(msg);
    EXPECT_TRUE(h.dispatches.empty());
    EXPECT_TRUE(h.core->exploration_enabled);  // Did NOT enter SAFETY_BLOCKED from reason text!
    EXPECT_EQ(h.core->tag_ch2_input_refresh_failure_count(), 0U);  // Did NOT enter MAP_REBUILD from reason text!
    EXPECT_EQ(h.core->tag_ch2_recovery_failure_count(), 1U);
  }

  // D14: Cross-pool check with IDENTICAL batch_id: pending frontier pool differs from active_batch
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    const auto orig_dec_id = h.decision_ids.back();
    auto msg = h.make_ok_result(0U);
    // Keep exact same batch_id, decision_id, and session_id so earlier checks pass,
    // but alter the active batch's candidate cell/goal so cross-pool check must reject it!
    BatchMsg tampered_pool = *h.latest_batch;
    tampered_pool.candidates.at(msg.selected_source_index).center_cell_x += 10;
    tampered_pool.candidates.at(msg.selected_source_index).goal_point.x += 5.0;
    msg.selected_goal.pose.position = tampered_pool.candidates.at(msg.selected_source_index).goal_point;
    h.core->handle_tag_ch2_decision_result(
      msg, tampered_pool, h.expected_source_indices, false);
    EXPECT_TRUE(h.dispatches.empty());
    // Also verify R05: TagCh2SelectionPolicy::complete_selection rejects stale request after cancellation!
    EXPECT_FALSE(h.core->params.tag_ch2_selection_policy->complete_selection(
      orig_dec_id, 0U, "ONLINE_SELECTED", "late", msg.selected_goal, 0U));
  }

  // R05: Policy pending_ is evicted on Stop and Reset as well
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    const auto d1 = h.decision_ids.back();
    auto msg = h.make_ok_result(0U);
    h.core->stop_exploration_session("STOP_CHECK_POLICY");
    EXPECT_FALSE(h.core->params.tag_ch2_selection_policy->complete_selection(
      d1, 0U, "ONLINE_SELECTED", "late_after_stop", msg.selected_goal, 0U));
  }
}

TEST(TagCh2V61ExplorerAcceptance, E01_To_E12_RecoveryStopAndIsolation)
{
  // E01 & E02: MAP_REBUILD_REQUIRED clears stale snapshot/batch, re-extracts fresh candidates & pose, creates new decision
  {
    ExplorerHarness h;
    int search_calls = 0;
    h.set_custom_search([&search_calls](const geometry_msgs::msg::Pose & p) {
        ++search_calls;
        FrontierSearchResult sr;
        FrontierCandidate c{{p.position.x + 2.0, p.position.y}, {p.position.x + 2.0, p.position.y}, 8};
        c.center_cell = {search_calls, 4};
        sr.frontiers.push_back(c);
        return sr;
      });
    h.core->try_send_next_goal();
    ASSERT_EQ(search_calls, 1);
    const auto old_batch_id = h.latest_batch->batch_id;
    const auto old_dec_id = h.decision_ids.back();

    ResultMsg rebuild;
    rebuild.session_id = h.latest_batch->session_id;
    rebuild.batch_id = old_batch_id;
    rebuild.decision_id = old_dec_id;
    rebuild.status = ResultMsg::STATUS_RESTART_REQUIRED;
    rebuild.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
    rebuild.query_cleanup_confirmed = true;
    h.deliver(rebuild);
    EXPECT_TRUE(h.batch_invalidated);
    EXPECT_FALSE(h.latest_batch.has_value());
    EXPECT_TRUE(h.recovery_timer_scheduled);
    EXPECT_TRUE(h.dispatches.empty());  // E11: no stale goal during rebuild

    // Move robot pose before next decision
    h.pose = make_pose(7.0, 6.0);
    h.fire_recovery_timer();
    ASSERT_EQ(search_calls, 2);
    ASSERT_EQ(h.decision_ids.size(), 2U);
    EXPECT_NE(h.decision_ids.back(), old_dec_id);
    ASSERT_TRUE(h.latest_batch.has_value());
    EXPECT_GT(h.latest_batch->batch_id, old_batch_id);
    h.deliver(h.make_ok_result(0U));
    ASSERT_EQ(h.dispatches.size(), 1U);
    EXPECT_DOUBLE_EQ(h.dispatches.front().goal_pose.pose.position.x, 9.0);
  }

  // E03: Consecutive rebuild count limit
  {
    ExplorerHarness h("FULL_PLANCOST_DA_DIRECTION_V1", "tag_ch2_refinement", false, 3U, 60.0);
    for (int i = 0; i < 3; ++i) {
      h.core->try_send_next_goal();
      ResultMsg rebuild;
      rebuild.session_id = h.latest_batch->session_id;
      rebuild.batch_id = h.latest_batch->batch_id;
      rebuild.decision_id = h.decision_ids.back();
      rebuild.status = ResultMsg::STATUS_RESTART_REQUIRED;
      rebuild.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
      rebuild.query_cleanup_confirmed = true;
      h.deliver(rebuild);
      if (i < 2) {
        ASSERT_TRUE(h.core->exploration_enabled);
        h.fire_recovery_timer();
      }
    }
    EXPECT_FALSE(h.core->exploration_enabled);
    EXPECT_FALSE(h.exploration_completed);
  }

  // E04: Consecutive rebuild wall-time limit
  {
    ExplorerHarness h("FULL_PLANCOST_DA_DIRECTION_V1", "tag_ch2_refinement", false, 10U, 2.0);
    h.core->try_send_next_goal();
    ResultMsg r1;
    r1.session_id = h.latest_batch->session_id;
    r1.batch_id = h.latest_batch->batch_id;
    r1.decision_id = h.decision_ids.back();
    r1.status = ResultMsg::STATUS_RESTART_REQUIRED;
    r1.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
    r1.query_cleanup_confirmed = true;
    h.deliver(r1);
    ASSERT_TRUE(h.core->exploration_enabled);
    h.steady_ns += 3'000'000'000LL;  // +3s > 2s wall-time limit
    h.fire_recovery_timer();
    h.core->try_send_next_goal();  // Note: fire_recovery_timer already stopped or next rebuild stops
    if (h.core->exploration_enabled) {
      ResultMsg r2;
      r2.session_id = h.latest_batch->session_id;
      r2.batch_id = h.latest_batch->batch_id;
      r2.decision_id = h.decision_ids.back();
      r2.status = ResultMsg::STATUS_RESTART_REQUIRED;
      r2.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
      r2.query_cleanup_confirmed = true;
      h.deliver(r2);
    }
    EXPECT_FALSE(h.core->exploration_enabled);
  }

  // E05: Unconfirmed cleanup forbids rebuild and stops session
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    ResultMsg unconf;
    unconf.session_id = h.latest_batch->session_id;
    unconf.batch_id = h.latest_batch->batch_id;
    unconf.decision_id = h.decision_ids.back();
    unconf.status = ResultMsg::STATUS_RESTART_REQUIRED;
    unconf.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
    unconf.query_cleanup_confirmed = false;
    h.deliver(unconf);
    EXPECT_FALSE(h.core->exploration_enabled);
    EXPECT_FALSE(h.recovery_timer_scheduled);
  }

  // E06: Stopped session cancels recovery timer and rejects late timer wakeup
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    ResultMsg r1;
    r1.session_id = h.latest_batch->session_id;
    r1.batch_id = h.latest_batch->batch_id;
    r1.decision_id = h.decision_ids.back();
    r1.status = ResultMsg::STATUS_RESTART_REQUIRED;
    r1.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
    r1.query_cleanup_confirmed = true;
    h.deliver(r1);
    EXPECT_TRUE(h.recovery_timer_scheduled);
    h.core->stop_exploration_session("USER_STOP");
    EXPECT_TRUE(h.recovery_timer_cancelled);
    const auto prev_decisions = h.decision_ids.size();
    h.fire_recovery_timer();
    EXPECT_EQ(h.decision_ids.size(), prev_decisions);
    EXPECT_FALSE(h.core->exploration_enabled);
  }

  // E07 & E10: Temporary matrix failure is NOT FRONTIER_EXHAUSTED and NEVER triggers baseline fallback
  {
    ExplorerHarness h("FULL_PLANCOST_DA_DIRECTION_V1", "tag_ch2_refinement", true);
    h.core->try_send_next_goal();
    ResultMsg fail;
    fail.session_id = h.latest_batch->session_id;
    fail.batch_id = h.latest_batch->batch_id;
    fail.decision_id = h.decision_ids.back();
    fail.status = ResultMsg::STATUS_NO_VALID_DECISION;
    fail.full_plancost_status = ResultMsg::FULL_STATUS_PARTIAL_MATRIX_UNUSABLE;
    fail.query_cleanup_confirmed = true;
    h.deliver(fail);
    EXPECT_FALSE(h.exploration_completed);
    EXPECT_FALSE(h.core->tag_ch2_baseline_fallback_pending());
    EXPECT_FALSE(h.core->tag_ch2_baseline_fallback_available());

    // Even if a producer sends baseline_fallback=true, Explorer blocks it in FULL_PLANCOST
    h.fire_recovery_timer();
    ResultMsg bad_fb = h.make_ok_result(0U);
    bad_fb.baseline_fallback = true;
    bad_fb.status = ResultMsg::STATUS_FALLBACK_SELECTED;
    h.deliver(bad_fb);
    EXPECT_FALSE(h.core->exploration_enabled);
    EXPECT_TRUE(h.dispatches.empty());
  }

  // E08: Real frontier exhaustion preserves normal completion path
  {
    ExplorerHarness h;
    h.set_custom_search([](const geometry_msgs::msg::Pose &) {return FrontierSearchResult{};});
    h.core->try_send_next_goal();
    EXPECT_TRUE(h.exploration_completed);
  }

  // E09: Legal recovery path after NavigateToPose ABORTED
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    h.deliver(h.make_ok_result(0U));
    ASSERT_EQ(h.dispatches.size(), 1U);
    const int d1 = h.dispatches.front().dispatch_id;
    h.core->goal_response_callback(d1, std::make_shared<FakeGoalHandle>(), true, "");
    h.core->get_result_callback(d1, action_msgs::msg::GoalStatus::STATUS_ABORTED, 1, "aborted");
    EXPECT_TRUE(h.core->exploration_enabled);
    EXPECT_FALSE(h.core->goal_in_progress);
    EXPECT_EQ(h.core->goal_state, GoalLifecycleState::IDLE);
    EXPECT_EQ(h.decision_ids.size(), 2U);
  }

  // E12: Unconfirmed previous NavigateToPose action triggered via real cancel lifecycle forbids new decision or action
  {
    ExplorerHarness h;
    h.core->try_send_next_goal();
    h.deliver(h.make_ok_result(0U));
    ASSERT_EQ(h.dispatches.size(), 1U);
    const int d1 = h.dispatches.front().dispatch_id;
    auto gh = std::make_shared<FakeGoalHandle>();
    h.core->goal_response_callback(d1, gh, true, "");
    h.core->request_active_goal_cancel("REAL_CANCEL_TEST");
    ASSERT_EQ(gh->cancel_calls, 1);
    ASSERT_TRUE(static_cast<bool>(gh->pending_cancel));
    // Cancel request sent, cancel callback accepted, BUT terminal goal result has NOT arrived yet -> still unconfirmed!
    gh->pending_cancel(true, "cancel_accepted_awaiting_terminal");
    EXPECT_FALSE(h.core->ready_for_shutdown());
    const auto dec_before = h.decision_ids.size();
    h.core->try_send_next_goal();
    EXPECT_EQ(h.decision_ids.size(), dec_before);
    EXPECT_EQ(h.dispatches.size(), 1U);
    // Once terminal CANCELED arrives, action settles and next decision is allowed.
    h.core->get_result_callback(d1, action_msgs::msg::GoalStatus::STATUS_CANCELED, 0, "canceled");
    EXPECT_TRUE(h.core->ready_for_shutdown());
    EXPECT_EQ(h.core->goal_state, GoalLifecycleState::IDLE);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V633BFiveModesAndWatchdog)
{
  for (const std::string strategy : {"original_mrtsp", "FULL_PLANCOST_DP_V1",
      "FULL_PLANCOST_DA_V1", "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"})
  {
    SCOPED_TRACE(strategy);
    const bool native = strategy == "original_mrtsp";
    ExplorerHarness h(strategy, native ? strategy : "tag_ch2_refinement");
    auto & core = *h.core;
    core.params.tag_ch2_run_id = "v633b-test";
    core.params.tag_ch2_candidate_export_enabled = !native;
    core.params.occ_threshold = 65;
    core.costmapCallback(OccupancyGrid2d(make_grid(14, 14, -1)));
    ASSERT_TRUE(core.all_blocked_since_ns_);
    EXPECT_EQ(core.blocked_reason_, "NO_VERIFIED_ENDPOINT");
    const auto start = h.steady_ns;
    for (int i = 1; i <= 19; ++i) {
      h.steady_ns += 1'000'000'000;
      const auto raw = *core.map;
      core.occupancyGridCallback(raw);
      ASSERT_TRUE(core.frontier_snapshot);
      EXPECT_EQ(core.frontier_snapshot->map_generation, core.map_generation);
      EXPECT_EQ(core.all_blocked_since_ns_, start);
      EXPECT_TRUE(core.exploration_enabled);
    }
    EXPECT_EQ(std::count_if(h.warnings.begin(), h.warnings.end(), [](auto & s) {
        return s.find("ENDPOINT_WAIT reason=") == 0;
      }), 4);
    h.steady_ns += 1'000'000'000;
    EXPECT_TRUE(core.check_endpoint_deadline());
    EXPECT_FALSE(core.check_endpoint_deadline());
    EXPECT_FALSE(core.exploration_enabled);
    EXPECT_TRUE(h.dispatches.empty());
    EXPECT_TRUE(h.decision_ids.empty());
    EXPECT_FALSE(h.exploration_completed);
    int events = 0;
    for (const auto & s : h.warnings) {
      if (s.find("EXPLORATION_SESSION_STOP_REQUESTED ") == 0) {
        EXPECT_NE(s.find("EXPLORATION_RECOVERY_EXHAUSTED:NO_VERIFIED_ENDPOINT"), s.npos);
        std::cout << strategy << " " << s << std::endl;
        ++events;
      }
    }
    EXPECT_EQ(events, 1);
  }
}

TEST(TagCh2V61ExplorerAcceptance, V633BTransientAndDefinitePendingVeto)
{
  ExplorerHarness h("original_mrtsp", "original_mrtsp");
  auto & c = *h.core;
  c.params.occ_threshold = 65;
  auto pending = c.get_frontier_snapshot(h.pose, 0.0).frontiers;
  ASSERT_FALSE(pending.empty());
  c.pending_frontier_sequence = pending;
  c.pending_frontier_selection_mode = "mrtsp";
  c.callbacks.wait_for_action_server = [](double) {return false;};
  c.try_send_next_goal();
  EXPECT_FALSE(c.pending_frontier_sequence.empty());
  EXPECT_FALSE(c.all_blocked_since_ns_);
  auto local = make_grid(14, 14, 0);
  local.header.frame_id = "odom";
  c.local_costmap = OccupancyGrid2d(local);
  c.try_send_next_goal();
  EXPECT_FALSE(c.pending_frontier_sequence.empty());
  EXPECT_EQ(c.blocked_reason_, "ENDPOINT_INPUT_INVALID");
  c.local_costmap = OccupancyGrid2d(make_grid(14, 14, 0));
  c.callbacks.wait_for_action_server = [&](double) {
      c.costmap = OccupancyGrid2d(make_grid(14, 14, 65));
      return true;
    };
  c.try_send_next_goal();
  EXPECT_TRUE(c.pending_frontier_sequence.empty());
  EXPECT_TRUE(c.pending_frontier_selection_mode.empty());
  EXPECT_FALSE(c.frontier_snapshot);
  EXPECT_TRUE(h.dispatches.empty());
  c.pending_frontier_sequence = pending;
  c.try_send_next_goal();
  EXPECT_TRUE(c.pending_frontier_sequence.empty());
  EXPECT_EQ(c.blocked_reason_, "ALL_ENDPOINTS_BLOCKED");
  c.callbacks.wait_for_action_server = [](double) {return true;};
  h.steady_ns += 19'000'000'000LL;
  c.costmapCallback(OccupancyGrid2d(make_grid(14, 14, 64)));
  ASSERT_EQ(h.dispatches.size(), 1U);
  EXPECT_FALSE(c.all_blocked_since_ns_);
  h.steady_ns += 2'000'000'000;
  EXPECT_FALSE(c.check_endpoint_deadline());
  c.try_send_next_goal();
  EXPECT_EQ(h.dispatches.size(), 1U);
}

TEST(TagCh2V61ExplorerAcceptance, V633BLocalVetoAndNaturalCompletion)
{
  for (const bool exhausted : {true, false}) {
    ExplorerHarness h("original_mrtsp", "original_mrtsp");
    auto & c = *h.core;
    c.local_costmap = OccupancyGrid2d(make_grid(14, 14, 97));
    c.try_send_next_goal();
    ASSERT_EQ(c.blocked_reason_, "ALL_ENDPOINTS_BLOCKED");
    ASSERT_TRUE(c.all_blocked_since_ns_);
    if (exhausted) {
      c.occupancyGridCallback(OccupancyGrid2d(make_grid(14, 14, 0)));
      EXPECT_TRUE(h.exploration_completed);
    }
    h.steady_ns += 20'000'000'000LL;
    EXPECT_EQ(c.check_endpoint_deadline(), !exhausted);
    EXPECT_TRUE(h.dispatches.empty());
    EXPECT_EQ(h.exploration_completed, exhausted);
    if (!exhausted) {
      EXPECT_FALSE(c.exploration_enabled);
      EXPECT_TRUE(std::any_of(h.warnings.begin(), h.warnings.end(), [](const auto & s) {
          return s.find("EXPLORATION_RECOVERY_EXHAUSTED:ALL_ENDPOINTS_BLOCKED") != s.npos;
        }));
    }
  }
}

TEST(TagCh2V61ExplorerAcceptance, V633BInvalidAndEmpty)
{
  ExplorerHarness h("original_mrtsp", "original_mrtsp");
  auto invalid = make_grid(14, 14, 0);
  invalid.header.frame_id = "odom";
  h.core->occupancyGridCallback(OccupancyGrid2d(invalid));
  EXPECT_EQ(h.core->blocked_reason_, "ENDPOINT_INPUT_INVALID");
  EXPECT_FALSE(h.exploration_completed);
  EXPECT_TRUE(h.dispatches.empty());
  ExplorerHarness empty("original_mrtsp", "original_mrtsp");
  empty.core->occupancyGridCallback(OccupancyGrid2d(make_grid(14, 14, 0)));
  EXPECT_TRUE(empty.exploration_completed);
  EXPECT_FALSE(empty.core->all_blocked_since_ns_);
  ExplorerHarness legacy("HEURISTIC");
  EXPECT_FALSE(legacy.core->requires_known_endpoint());
}

TEST(TagCh2V61ExplorerAcceptance, V633BArchived87023)
{
  const char * path = std::getenv("TAG_CH2_87023_FIXTURE");
  if (!path) {GTEST_SKIP() << "Use test/prepare_v633b_replay.py with the private 87023 archive";}
  std::string root = std::string(path) + "/";
  std::ifstream cases(root + "cases");
  double dx, dy, x, y, z, w;
  ASSERT_TRUE(cases >> dx >> dy >> x >> y >> z >> w);
  for (int i = 0; i < 9; ++i) {
    SCOPED_TRACE(i);
    ExplorerHarness h("original_mrtsp", "original_mrtsp");
    h.pose = make_pose(x + dx, y + dy);
    h.pose.orientation.z = z;
    h.pose.orientation.w = w;
    auto & c = *h.core;
    c.params.frontier_map_optimization_enabled = true;
    c.params.occ_threshold = 65;
    c.params.frontier_candidate_min_goal_distance_m = 0.8;
    c.params.frontier_selection_min_distance = 0.8;
    c.params.escape_enabled = true;
    c.params.dp_solver_candidate_limit = 12;
    c.params.dp_planning_horizon = 8;
    c.params.goal_skip_on_blocked_goal = true;
    c.params.tag_ch2_candidate_export_enabled = false;
    for (int j = 0; j < 3; ++j) {
      int id, width, height;
      int64_t stamp;
      std::string frame;
      double res, ox, oy;
      ASSERT_TRUE(cases >> id >> frame >> stamp >> width >> height >> res >> ox >> oy);
      ASSERT_EQ(id, i * 3 + j);
      auto m = make_grid(width, height, 0);
      m.header.frame_id = frame;
      m.header.stamp.sec = stamp / 1000000000;
      m.header.stamp.nanosec = stamp % 1000000000;
      m.info.resolution = res;
      m.info.origin.position.x = ox;
      m.info.origin.position.y = oy;
      ASSERT_TRUE(std::ifstream(root + std::to_string(id), std::ios::binary).read(
          reinterpret_cast<char *>(m.data.data()), m.data.size()));
      if (j == 0) {c.ingestRawMapUpdate(OccupancyGrid2d(m));}
      if (j == 1) {c.costmap = OccupancyGrid2d(m);}
      if (j == 2) {
        c.local_costmap = OccupancyGrid2d(m);
        h.ros_ns = stamp;
        c.callbacks.lookup_grid_tf = [=](auto &, auto &, int64_t t) {
            EXPECT_EQ(t, stamp);
            geometry_msgs::msg::TransformStamped tf;
            tf.header = m.header;
            tf.child_frame_id = "map";
            tf.transform.rotation.w = 1;
            tf.transform.translation.x = -dx;
            tf.transform.translation.y = -dy;
            return std::optional<geometry_msgs::msg::TransformStamped>{tf};
          };
      }
    }
    c.try_send_next_goal();
    ASSERT_TRUE(c.frontier_snapshot);
    const auto & pool = c.frontier_snapshot->frontiers;
    ASSERT_FALSE(pool.empty());
    auto options = c.frontier_search_options();
    ASSERT_TRUE(options.require_known_endpoint);
    options.require_known_endpoint = false;
    auto previous = get_frontier(h.pose, *c.decision_map, *c.costmap, c.local_costmap,
      c.frontier_snapshot->min_goal_distance, true, options);
    ASSERT_EQ(previous.frontiers.size(), pool.size() + c.frontier_snapshot->endpoint_excluded);
    int changed = 0;
    size_t retained = 0;
    for (const auto & old : previous.frontiers) {
      ASSERT_TRUE(old.goal_point);
      const auto global = world_point_cost(c.costmap, *old.goal_point);
      const bool valid = world_point_cost(c.map, *old.goal_point) == 0 &&
        global && *global >= 0 && *global < 65;
      if (retained == pool.size() || pool[retained].start_cell != old.start_cell) {
        EXPECT_FALSE(valid) << "excluded a valid endpoint";
        continue;
      }
      const auto & f = pool[retained++];
      EXPECT_EQ(valid, old.goal_point == f.goal_point);
      EXPECT_EQ(old.center_cell, f.center_cell);
      EXPECT_EQ(old.centroid, f.centroid);
      EXPECT_EQ(old.size, f.size);
      ASSERT_TRUE(f.goal_point);
      EXPECT_EQ(world_point_cost(c.map, *f.goal_point), 0);
      auto cost = world_point_cost(c.costmap, *f.goal_point);
      ASSERT_TRUE(cost);
      EXPECT_GE(*cost, 0);
      EXPECT_LT(*cost, 65);
      if (old.goal_point != f.goal_point) {++changed;}
    }
    EXPECT_EQ(retained, pool.size());
    EXPECT_GT(changed, 0);
    const auto original_order = c.build_mrtsp_frontier_sequence(previous.frontiers, h.pose);
    ASSERT_EQ(original_order.size(), 8U);
    size_t old_unknown = 0;
    for (const auto & target : original_order) {
      ASSERT_TRUE(target.goal_point);
      if (world_point_cost(c.costmap, *target.goal_point) == -1) {++old_unknown;}
    }
    EXPECT_GT(old_unknown, 0U);
    ASSERT_EQ(h.dispatches.size(), 1U);
    ASSERT_TRUE(h.decision_ids.empty());
    const auto & req = h.dispatches.front();
    EXPECT_EQ(req.frontier_sequence.size(), 8U);
    const auto & p = req.goal_pose.pose.position;
    ASSERT_TRUE(req.frontier);
    EXPECT_EQ(req.frontier->goal_point, std::make_pair(p.x, p.y));
    EXPECT_EQ(world_point_cost(c.map, {p.x, p.y}), 0);
    EXPECT_FALSE(c.endpoint_cost_status({p.x, p.y}, "dispatch"));
    std::cout << "87023 sample=" << i << " old_unknown=" << old_unknown
              << " retained=" << pool.size() << " excluded=" << c.frontier_snapshot->endpoint_excluded
              << " changed=" << changed
              << " dispatch=" << p.x << "," << p.y << std::endl;
  }
}

TEST(TagCh2V61ExplorerAcceptance, V633DNativeCannotEnableFullFeedback)
{
  ExplorerHarness native("FULL_PLANCOST_DA_DIRECTION_V1", "original_mrtsp");
  EXPECT_FALSE(native.core->is_full_plancost_strategy());
  ExplorerHarness full;
  EXPECT_TRUE(full.core->is_full_plancost_strategy());
}

TEST(TagCh2V61ExplorerAcceptance, V633BKnownEndpointNativeParity)
{
  ExplorerHarness h("original_mrtsp", "original_mrtsp");
  auto & c = *h.core;
  c.params.dp_solver_candidate_limit = 12;
  c.params.dp_planning_horizon = 8;
  auto m = make_grid(40, 40, 0);
  c.costmap = OccupancyGrid2d(m);
  c.local_costmap = OccupancyGrid2d(m);
  for (int i = 0; i < 16; ++i) {
    for (int y = 0; y < 3; ++y) {
      for (int x = 0; x < 3; ++x) {
        m.data[(7 + i / 4 * 9 + y) * 40 + 7 + i % 4 * 9 + x] = -1;
      }
    }
  }
  c.ingestRawMapUpdate(OccupancyGrid2d(m));
  c.refresh_decision_map();
  auto options = c.frontier_search_options();
  options.require_known_endpoint = false;
  const auto old = get_frontier(h.pose, *c.decision_map, *c.costmap, c.local_costmap,
    0.0, true, options);
  ASSERT_EQ(old.frontiers.size(), 16U);
  const auto expected = c.build_mrtsp_frontier_sequence(old.frontiers, h.pose);
  ASSERT_EQ(expected.size(), 8U);
  c.mrtsp_order_cache.reset();
  c.try_send_next_goal();
  ASSERT_EQ(h.dispatches.size(), 1U);
  ASSERT_TRUE(c.frontier_snapshot);
  const auto & pool = c.frontier_snapshot->frontiers;
  ASSERT_EQ(pool.size(), old.frontiers.size());
  for (size_t i = 0; i < pool.size(); ++i) {
    EXPECT_EQ(pool[i].goal_point, old.frontiers[i].goal_point);
    EXPECT_EQ(pool[i].center_cell, old.frontiers[i].center_cell);
  }
  const auto & actual = h.dispatches.front().frontier_sequence;
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(actual[i].goal_point, expected[i].goal_point);
    EXPECT_EQ(actual[i].center_cell, expected[i].center_cell);
  }
}

TEST(TagCh2V61ExplorerAcceptance, F12_OriginalMrtspPreservedAndConfigIsolated)
{
  // F12: Original MRTSP independent entry preserved
  ExplorerHarness h("original_mrtsp", "original_mrtsp", false);
  h.core->try_send_next_goal();
  EXPECT_TRUE(h.decision_ids.empty());
  ASSERT_EQ(h.dispatches.size(), 1U);
  EXPECT_EQ(h.dispatches.front().goal_kind, "frontier");

  // Verify production explorer config disables tag_ch2_baseline_fallback_enabled
  std::ifstream cfg_in(TAG_CH2_V6_1_EXPLORER_YAML_PATH);
  ASSERT_TRUE(cfg_in.is_open());
  std::ostringstream ss;
  ss << cfg_in.rdbuf();
  const auto content = ss.str();
  EXPECT_NE(content.find("tag_ch2_baseline_fallback_enabled: false"), std::string::npos);
  EXPECT_EQ(content.find("tag_ch2_baseline_fallback_enabled: true"), std::string::npos);
}
TEST(TagCh2V61ExplorerAcceptance, V641GeometryWake)
{
  for (int order : {0, 1, 2}) {
    ExplorerHarness h("FULL_PLANCOST_DA_DIRECTION_V1", "tag_ch2_refinement", false, 3U, 60.0);
    h.core->try_send_next_goal();
    ASSERT_TRUE(h.latest_batch);
    ResultMsg r;
    r.session_id = h.latest_batch->session_id;
    r.batch_id = h.latest_batch->batch_id;
    r.decision_id = h.decision_ids.back();
    r.status = ResultMsg::STATUS_RESTART_REQUIRED;
    r.full_plancost_status = ResultMsg::FULL_STATUS_MAP_REBUILD_REQUIRED;
    r.query_cleanup_confirmed = true;
    auto costs = [&]() {h.core->costmapCallback(OccupancyGrid2d(make_grid(14,14,0)));};
    const auto original = *h.core->map;  // Preserve the known/unknown frontier.
    auto map = [&]() {h.core->occupancyGridCallback(original);};
    if (order == 2) {map(); costs();}
    h.deliver(r);
    if (order == 0) {
      map(); map();
      h.core->costmapCallback(OccupancyGrid2d(make_grid(15,14,0)));
      EXPECT_EQ(h.decision_ids.size(), 1U);
      costs();
    } else if (order == 1) {
      costs(); costs(); EXPECT_EQ(h.decision_ids.size(), 1U); map();
    }
    EXPECT_TRUE(h.recovery_timer_cancelled);
    EXPECT_EQ(h.decision_ids.size(), 2U);
    map(); costs();
    EXPECT_EQ(h.decision_ids.size(), 2U);
    EXPECT_TRUE(h.dispatches.empty());
  }
}

TEST(TagCh2V61ExplorerAcceptance, VerifiedExhaustionWindow)
{
  for (const std::string strategy : {"original_mrtsp", "FULL_PLANCOST_DP_V1",
      "FULL_PLANCOST_DA_V1", "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"})
  {
    for (const std::string fault : {"none", "raw", "global", "initial", "abort", "tf",
        "invalid", "uncertain", "restored", "stop", "gap"})
    {
      SCOPED_TRACE(strategy + "/" + fault);
      const bool native = strategy == "original_mrtsp";
      ExplorerHarness h(strategy, native ? strategy : "tag_ch2_refinement");
      auto & c = *h.core;
      c.params.tag_ch2_candidate_export_enabled = !native;
      c.params.occ_threshold = 65;
      c.params.return_to_start_on_complete = true;
      c.record_start_pose(make_pose(3, 3));
      int completions = 0;
      c.callbacks.on_exploration_complete = [&]() {++completions;};
      auto raw = c.map->map();
      auto global = make_grid(14, 14, -1);
      raw.header.stamp.sec = global.header.stamp.sec = 1;
      if (fault != "initial") {
        c.dispatch_goal_request("navigate_to_pose", geometry_msgs::msg::PoseStamped(), native ? "frontier" : "tag_ch2_refinement",
          std::nullopt, {}, "test");
        const int id = h.dispatches.back().dispatch_id;
        c.goal_response_callback(id, std::make_shared<FakeGoalHandle>(), true, "");
        c.occupancyGridCallback(OccupancyGrid2d(raw));
        c.costmapCallback(OccupancyGrid2d(global));
        c.get_result_callback(id, fault == "abort" ? 6 : (native ? 5 : 4), 0, "");
      } else {
        c.costmapCallback(OccupancyGrid2d(global));
      }
      ASSERT_TRUE(c.all_blocked_since_ns_);
      ASSERT_EQ(c.blocked_reason_, "NO_VERIFIED_ENDPOINT");
      for (int i = 2; i <= 20; ++i) {
        h.steady_ns = h.ros_ns = i * 1'000'000'000LL;
        if (fault == "gap" && i < 10) {continue;}
        if (fault != "raw") {raw.header.stamp.sec = i;}
        if (fault != "global") {global.header.stamp.sec = i;}
        c.occupancyGridCallback(OccupancyGrid2d(raw));
        c.costmapCallback(OccupancyGrid2d(global));
        EXPECT_EQ(completions, 0);
        ASSERT_TRUE(c.exploration_enabled);
      }
      if (fault == "tf") {
        c.callbacks.get_current_pose = []() {return std::optional<geometry_msgs::msg::Pose>{};};
      }
      if (fault == "invalid") {
        global.header.frame_id = "bad";
        c.costmapCallback(OccupancyGrid2d(global));
      }
      if (fault == "uncertain") {c.ours_endgame_action_uncertain_ = true;}
      if (fault == "stop") {c.stop_exploration_session("BUDGET");}
      h.steady_ns = h.ros_ns = 21'000'000'000LL;
      if (fault == "restored") {
        auto free_grid = make_grid(14, 14, 0);
        free_grid.header.stamp.sec = 21;
        c.local_costmap = OccupancyGrid2d(free_grid);
        c.costmapCallback(OccupancyGrid2d(free_grid));
        EXPECT_TRUE(c.exploration_enabled);
        EXPECT_FALSE(c.all_blocked_since_ns_);
        EXPECT_EQ(completions, 0);
        continue;
      }
      EXPECT_EQ(c.check_endpoint_deadline(), fault != "stop");
      EXPECT_FALSE(c.check_endpoint_deadline());
      EXPECT_EQ(completions, fault == "none" ? 1 : 0);
      if (fault == "none") {
        ASSERT_EQ(h.dispatches.size(), 2U);
        EXPECT_EQ(h.dispatches.back().goal_kind, "return_to_start");
      } else {
        EXPECT_FALSE(c.exploration_enabled);
      }
    }
  }
}

}  // namespace
}  // namespace frontier_exploration_ros2
