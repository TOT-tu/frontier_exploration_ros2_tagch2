#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <functional>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <action_msgs/msg/goal_status.hpp>

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{
namespace
{
geometry_msgs::msg::Pose make_pose(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x; p.position.y = y;
  p.orientation.w = std::cos(yaw * 0.5); p.orientation.z = std::sin(yaw * 0.5);
  return p;
}

nav_msgs::msg::OccupancyGrid make_grid(int width, int height, int8_t value)
{
  nav_msgs::msg::OccupancyGrid g;
  g.header.frame_id = "map";
  g.header.stamp.sec = 1;
  g.info.width = static_cast<uint32_t>(width); g.info.height = static_cast<uint32_t>(height);
  g.info.resolution = 1.0; g.info.origin.orientation.w = 1.0;
  g.data.assign(static_cast<std::size_t>(width * height), value);
  return g;
}

struct DispatchCapture {GoalDispatchRequest request; bool dispatched{false};};

class TestGoalHandle : public GoalHandleInterface
{
public:
  void cancel_goal_async(
    std::function<void(bool, const std::string &)> callback) override
  {
    cancel_callback = std::move(callback);
  }
  std::function<void(bool, const std::string &)> cancel_callback;
};

std::unique_ptr<FrontierExplorerCore> make_core(
  bool tag_mode, const std::shared_ptr<DispatchCapture> & capture,
  FrontierSequence & selected, geometry_msgs::msg::Pose current,
  double min_distance = 0.0)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = tag_mode ? "tag_ch2_refinement" : "original_mrtsp";
  params.frontier_selection_min_distance = min_distance;
  params.frontier_map_optimization_enabled = false;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return int64_t{1'000'000'000};};
  callbacks.get_current_pose = [current]() {return std::optional<geometry_msgs::msg::Pose>{current};};
  callbacks.wait_for_action_server = [](double) {return true;};
  callbacks.dispatch_goal_request = [capture](const GoalDispatchRequest & request) {
      capture->request = request; capture->dispatched = true;
    };
  callbacks.request_tag_ch2_decision = [&selected](
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence & sequence) {
      selected = sequence; return true;
    };
  callbacks.log_debug = [](const std::string &) {};
  callbacks.log_info = [](const std::string &) {};
  callbacks.log_warn = [](const std::string &) {};
  callbacks.log_error = [](const std::string &) {};
  auto core = std::make_unique<FrontierExplorerCore>(params, callbacks);
  auto map = make_grid(14, 14, -1);
  for (int y = 3; y <= 9; ++y) {
    for (int x = 3; x <= 9; ++x) {map.data[static_cast<std::size_t>(y * 14 + x)] = 0;}
  }
  const auto costs = make_grid(14, 14, 0);
  core->map = OccupancyGrid2d(map); core->decision_map = OccupancyGrid2d(map);
  core->costmap = OccupancyGrid2d(costs);
  core->local_costmap = OccupancyGrid2d(costs);
  return core;
}

TEST(UnifiedNavigationDispatch, CompletionReturnRetriesOnlyConfirmedAborts)
{
  for (const std::string strategy : {"original_mrtsp", "FULL_PLANCOST_DP_V1",
      "FULL_PLANCOST_DA_V1", "FULL_PLANCOST_DIRECTION_V1", "FULL_PLANCOST_DA_DIRECTION_V1"})
  {
    for (const std::string outcome : {"success", "exhaust", "stop", "unknown", "cancel", "reject"}) {
      auto capture = std::make_shared<DispatchCapture>();
      FrontierSequence selected;
      auto pose = make_pose(4, 4, 0);
      auto c = make_core(strategy != "original_mrtsp", capture, selected, pose);
      c->params.tag_ch2_selection_strategy = strategy;
      int64_t now = 1;
      int exhausted = 0, returned = 0;
      std::string failure;
      c->callbacks.steady_now_ns = [&]() {return now;};
      c->callbacks.on_exploration_complete = [&]() {++exhausted;};
      c->callbacks.on_return_to_start_succeeded = [&](int) {++returned;};
      c->callbacks.log_warn = [&](const auto & msg) {failure += msg;};
      geometry_msgs::msg::PoseStamped home;
      home.header.frame_id = "map";
      home.pose = make_pose(8, 8, 0);
      c->start_pose = home;
      c->handle_exploration_complete(pose);
      ASSERT_TRUE(capture->dispatched);
      const int first = c->current_dispatch_id;
      for (int i = 0; i < 3; ++i) {
        ASSERT_EQ(c->current_dispatch_id, first + i);
        ASSERT_EQ(capture->request.goal_kind, "return_to_start");
        EXPECT_DOUBLE_EQ(capture->request.goal_pose.pose.position.x, 8);
        if (outcome == "reject") {
          c->goal_response_callback(first, nullptr, false, "rejected");
          break;
        }
        c->goal_response_callback(first + i, std::make_shared<TestGoalHandle>(), true, "");
        if (i) {c->get_result_callback(first, 4, 0, "stale");}
        if (outcome == "unknown" || outcome == "cancel") {
          c->get_result_callback(first, outcome == "unknown" ? 0 : 5, 0, "");
          break;
        }
        if (outcome == "success" && i == 1) {
          c->get_result_callback(first + i, 4, 0, "");
          break;
        }
        c->get_result_callback(first + i, 6, 0, "aborted");
        if (i == 2) {break;}
        if (outcome == "stop") {c->stop_exploration_session("control_stop"); break;}
        now += (i + 1) * 1'000'000'000LL - 1;
        c->try_send_next_goal();
        EXPECT_EQ(c->current_dispatch_id, first + i);
        ++now;
        c->poll_completion_return();
      }
      now += 30'000'000'000LL;
      c->poll_completion_return();
      c->try_send_next_goal();
      EXPECT_EQ(c->current_dispatch_id, first + (outcome == "success" ? 1 : outcome == "exhaust" ? 2 : 0));
      EXPECT_EQ(returned, outcome == "success" ? 1 : 0);
      EXPECT_EQ(exhausted, 1);
      EXPECT_TRUE(selected.empty());
      EXPECT_EQ(failure.find("ENDPOINT_WAIT"), std::string::npos);
      if (outcome == "exhaust") {EXPECT_NE(failure.find("RETURN_TO_START_ABORTED"), std::string::npos);}
    }
  }
}

using GridTf = geometry_msgs::msg::TransformStamped;

GridTf map_to_odom(double x)
{
  GridTf tf;
  tf.header.frame_id = "odom";
  tf.child_frame_id = "map";
  tf.header.stamp.sec = 1;
  tf.transform.translation.x = x;
  tf.transform.rotation.w = 1;
  return tf;
}

TEST(UnifiedNavigationDispatch, LocalGridUsesStampedTransformBeforeDispatch)
{
  for (int mode : {0, 1, 2, 3}) {
    auto capture = std::make_shared<DispatchCapture>();
    FrontierSequence selected;
    auto core = make_core(true, capture, selected, make_pose(4, 4, 0));
    core->try_send_next_goal();
    ASSERT_FALSE(selected.empty());
    const auto pt = selected.front().goal_point.value();
    auto m = make_grid(14, 14, 0);
    m.header.frame_id = "odom";
    const auto cell = OccupancyGrid2d(m).worldToMap(pt.first, pt.second);
    auto & raw = m.data.at(cell.second * 14 + cell.first);
    auto & transformed = m.data.at(cell.second * 14 + cell.first + 1);
    raw = mode == 0 ? 97 : 0;
    transformed = mode == 1 ? 97 : 0;
    core->local_costmap = OccupancyGrid2d(m);
    int calls = 0;
    core->callbacks.lookup_grid_tf = [&](const std::string & to, const std::string & from,
      int64_t stamp) -> std::optional<GridTf> {
        EXPECT_EQ(to, "odom");
        EXPECT_EQ(from, "map");
        EXPECT_EQ(stamp, 1000000000LL);
        ++calls;
        if (mode == 2 || (mode == 3 && calls > 1)) {return std::nullopt;}
        return map_to_odom(1);
      };
    std::string log;
    core->callbacks.log_info = [&](const std::string & s) {log += s;};
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = pt.first;
    goal.pose.position.y = pt.second;
    EXPECT_EQ(core->accept_tag_ch2_decision(
      1, 0, goal, "ONLINE_SELECTED", "test", "session", 42, 0), mode == 0);
    EXPECT_EQ(capture->dispatched, mode == 0);
    EXPECT_NE(log.find("decision=1 batch=42"), std::string::npos);
    EXPECT_NE(log.find(mode >= 2 ? "LOCAL_TF_UNAVAILABLE" :
      (mode == 1 ? "cost=97" : "cost=0")), std::string::npos);
    if (mode == 3) {EXPECT_NE(log.find("phase=dispatch"), std::string::npos);}
  }
}

TEST(UnifiedNavigationDispatch, LocalGridRotationBoundsAndFailureStates)
{
  auto capture = std::make_shared<DispatchCapture>();
  FrontierSequence unused;
  auto core = make_core(false, capture, unused, make_pose(4, 4, 0));
  auto m = make_grid(14, 14, 0);
  m.header.frame_id = "odom";
  core->params.occ_threshold = 65;
  auto tf = map_to_odom(10);
  tf.transform.rotation = make_pose(0, 0, 1.5707963267948966).orientation;
  core->callbacks.lookup_grid_tf = [&](auto &, auto &, int64_t) {return tf;};
  auto check = [&]() {
      core->local_costmap = OccupancyGrid2d(m);
      return core->endpoint_cost_status({2.5, 3.5}, "test").value_or("PASS");
    };
  m.data[2 * 14 + 6] = 65;
  EXPECT_NE(check().find("cost=65"), std::string::npos);
  m.data[2 * 14 + 6] = -1;
  EXPECT_EQ(check(), "LOCAL_COST_UNKNOWN_OR_INVALID");
  tf.header.stamp.nanosec = 1;
  EXPECT_EQ(check(), "LOCAL_TF_INVALID");
  tf = map_to_odom(100);
  EXPECT_EQ(check(), "PASS");
  EXPECT_EQ(core->endpoint_cost_status({100, 100}, "test"), "GLOBAL_COST_UNVERIFIED");
  m.header.frame_id = "map";
  m.data[3 * 14 + 2] = 64;
  EXPECT_EQ(check(), "PASS");
  m.header.frame_id.clear();
  EXPECT_EQ(check(), "LOCAL_GRID_INVALID");
  m.header.frame_id = "map";
  m.header.stamp.sec = 2;
  EXPECT_EQ(check(), "LOCAL_GRID_STALE_OR_FUTURE");
  core->callbacks.now_ns = [] {return 3000000001LL;};
  EXPECT_EQ(check(), "LOCAL_GRID_STALE_OR_FUTURE");
}

TEST(UnifiedNavigationDispatch, ActiveCheckTracksTransformedGoalWithAndWithoutAdjustment)
{
  for (int scenario = 0; scenario < 4; ++scenario) {
    const bool tag = scenario % 2;
    const bool explicit_endpoint = scenario >= 2;
    auto capture = std::make_shared<DispatchCapture>();
    FrontierSequence unused;
    const auto pose = make_pose(4, 4, 0);
    auto core = make_core(tag, capture, unused, pose, 2.0);
    core->params.goal_skip_on_blocked_goal = true;
    core->callbacks.lookup_grid_tf = [](auto &, auto &, int64_t) {return map_to_odom(1);};
    auto m = make_grid(14, 14, 0);
    m.header.frame_id = "odom";
    core->local_costmap = OccupancyGrid2d(m);
    FrontierLike near{{4.1, 4.1}, {4.1, 4.1}, 10};
    if (!explicit_endpoint) {
      near.goal_point.reset();
    } else if (tag) {
      core->params.tag_ch2_selection_strategy = "FULL_PLANCOST_DP_V1";
    }
    ASSERT_TRUE(tag ? core->send_selected_frontier_goal(near, pose, "ONLINE_SELECTED", "test") :
      core->send_frontier_goal({near}, pose, "test", false));
    ASSERT_TRUE(capture->dispatched);
    const auto & p = capture->request.goal_pose.pose.position;
    if (explicit_endpoint) {
      ASSERT_DOUBLE_EQ(p.x, 4.1);
      ASSERT_DOUBLE_EQ(p.y, 4.1);
    } else {
      ASSERT_GT(std::hypot(p.x - 4.1, p.y - 4.1), 1.0);
    }
    auto handle = std::make_shared<TestGoalHandle>();
    core->goal_response_callback(core->current_dispatch_id, handle, true, "");
    const auto cell = OccupancyGrid2d(m).worldToMap(p.x, p.y);
    m.data.at(cell.second * 14 + cell.first) = 97;
    core->localCostmapCallback(OccupancyGrid2d(m));
    EXPECT_FALSE(handle->cancel_callback);
    m.data.at(cell.second * 14 + cell.first + 1) = 97;
    core->localCostmapCallback(OccupancyGrid2d(m));
    EXPECT_TRUE(handle->cancel_callback);
  }
}

TEST(UnifiedNavigationDispatch, TagAndOriginalUseSameProductionGoalBuilder)
{
  const auto current = make_pose(4.0, 4.0, 0.7);
  auto original_capture = std::make_shared<DispatchCapture>(); FrontierSequence ignored;
  auto original = make_core(false, original_capture, ignored, current);
  original->try_send_next_goal();
  ASSERT_TRUE(original_capture->dispatched);

  auto tag_capture = std::make_shared<DispatchCapture>(); FrontierSequence selected;
  auto tag = make_core(true, tag_capture, selected, current);
  ASSERT_FALSE(tag->get_frontier_snapshot(current, 0.0).frontiers.empty());
  tag->try_send_next_goal();
  ASSERT_FALSE(selected.empty());
  const auto & frontier = selected.front();
  geometry_msgs::msg::PoseStamped endpoint;
  endpoint.header.frame_id = "map";
  endpoint.pose.position.x = frontier.goal_point->first;
  endpoint.pose.position.y = frontier.goal_point->second;
  ASSERT_TRUE(tag->accept_tag_ch2_decision(
    1U, 0U, endpoint, "ONLINE_SELECTED", "test", "session", 1U,
    17U));
  ASSERT_TRUE(tag_capture->dispatched);
  EXPECT_EQ(original_capture->request.goal_pose.header.frame_id, tag_capture->request.goal_pose.header.frame_id);
  EXPECT_DOUBLE_EQ(original_capture->request.goal_pose.pose.position.x, tag_capture->request.goal_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(original_capture->request.goal_pose.pose.position.y, tag_capture->request.goal_pose.pose.position.y);
  EXPECT_DOUBLE_EQ(original_capture->request.goal_pose.pose.orientation.z, tag_capture->request.goal_pose.pose.orientation.z);
  EXPECT_EQ(tag_capture->request.frontier->centroid, original_capture->request.frontier->centroid);
  EXPECT_EQ(tag_capture->request.tag_ch2_selected_source_index, 17U);
}

TEST(UnifiedNavigationDispatch, BlockedSelectedFrontierIsRejectedBeforeActionDispatch)
{
  auto capture = std::make_shared<DispatchCapture>(); FrontierSequence selected;
  auto core = make_core(true, capture, selected, make_pose(4.0, 4.0, 0.0));
  ASSERT_FALSE(core->get_frontier_snapshot(make_pose(4.0, 4.0, 0.0), 0.0).frontiers.empty());
  core->try_send_next_goal();
  ASSERT_FALSE(selected.empty());
  const auto & frontier = selected.front();
  const auto [x, y] = core->frontier_position(frontier);
  auto blocked = make_grid(14, 14, 0);
  blocked.data[static_cast<std::size_t>(static_cast<int>(y) * 14 + static_cast<int>(x))] = 100;
  core->costmap = OccupancyGrid2d(blocked);
  geometry_msgs::msg::PoseStamped endpoint;
  endpoint.header.frame_id = "map";
  endpoint.pose.position.x = frontier.goal_point->first;
  endpoint.pose.position.y = frontier.goal_point->second;
  EXPECT_FALSE(core->accept_tag_ch2_decision(
    1U, 0U, endpoint, "ONLINE_SELECTED", "blocked", "session", 1U,
    19U));
  EXPECT_FALSE(capture->dispatched);
}

TEST(UnifiedNavigationDispatch, NearTargetAdjustmentIsSharedForLegacyCenterOnlyInputs)
{
  const auto current = make_pose(4.0, 4.0, 0.9);
  auto original_capture = std::make_shared<DispatchCapture>(); FrontierSequence ignored;
  auto original = make_core(false, original_capture, ignored, current, 2.0);
  FrontierLike near_frontier{{4.1, 4.1}, {4.1, 4.1}, 10};
  near_frontier.goal_point.reset();
  ASSERT_TRUE(original->send_frontier_goal({near_frontier}, current, "near", false));
  ASSERT_TRUE(original_capture->dispatched);

  auto tag_capture = std::make_shared<DispatchCapture>(); FrontierSequence ignored_tag;
  auto tag = make_core(true, tag_capture, ignored_tag, current, 2.0);
  ASSERT_TRUE(tag->send_selected_frontier_goal(near_frontier, current, "ONLINE_SELECTED", "near"));
  ASSERT_TRUE(tag_capture->dispatched);

  const auto & original_pose = original_capture->request.goal_pose;
  const auto & tag_pose = tag_capture->request.goal_pose;
  const double adjustment = std::hypot(
    original_pose.pose.position.x - near_frontier.center_point.first,
    original_pose.pose.position.y - near_frontier.center_point.second);
  EXPECT_GT(adjustment, 0.0);
  EXPECT_DOUBLE_EQ(original_pose.pose.position.x, tag_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(original_pose.pose.position.y, tag_pose.pose.position.y);
  EXPECT_DOUBLE_EQ(original_pose.pose.orientation.z, tag_pose.pose.orientation.z);
  EXPECT_EQ(original_pose.header.frame_id, tag_pose.header.frame_id);
  EXPECT_EQ(original_capture->request.frontier->centroid, tag_capture->request.frontier->centroid);
  EXPECT_EQ(original_capture->request.goal_kind, "frontier");
  EXPECT_EQ(tag_capture->request.goal_kind, "tag_ch2_refinement");
}

TEST(UnifiedNavigationDispatch, LegacyTagStillAdjustsExplicitNearTarget)
{
  const auto pose = make_pose(4.0, 4.0, 0.9);
  auto capture = std::make_shared<DispatchCapture>();
  FrontierSequence ignored;
  auto core = make_core(true, capture, ignored, pose, 2.0);
  const FrontierLike near{{4.1, 4.1}, {4.1, 4.1}, 10};
  ASSERT_TRUE(core->send_selected_frontier_goal(near, pose, "ONLINE_SELECTED", "legacy"));
  ASSERT_TRUE(capture->dispatched);
  const auto & p = capture->request.goal_pose.pose.position;
  EXPECT_GT(std::hypot(p.x - 4.1, p.y - 4.1), 1.0);
}

TEST(UnifiedNavigationDispatch, NearTargetWithoutEligibleReplacementKeepsCandidateEndpoint)
{
  auto capture = std::make_shared<DispatchCapture>(); FrontierSequence ignored;
  auto core = make_core(true, capture, ignored, make_pose(4.0, 4.0, 0.9), 2.0);
  auto occupied_map = make_grid(14, 14, 100);
  core->map = OccupancyGrid2d(occupied_map);
  const FrontierLike near_frontier{{4.1, 4.1}, {4.1, 4.1}, 10};
  ASSERT_TRUE(core->send_selected_frontier_goal(near_frontier, make_pose(4.0, 4.0, 0.9),
    "ONLINE_SELECTED", "no replacement"));
  ASSERT_TRUE(capture->dispatched);
  EXPECT_DOUBLE_EQ(capture->request.goal_pose.pose.position.x, 4.1);
  EXPECT_DOUBLE_EQ(capture->request.goal_pose.pose.position.y, 4.1);
}

TEST(UnifiedNavigationDispatch, FrontierKindsShareTrustedTerminalSettle)
{
  for (const bool tag_mode : {false, true}) {
    auto capture = std::make_shared<DispatchCapture>(); FrontierSequence ignored;
    auto core = make_core(tag_mode, capture, ignored, make_pose(4.0, 4.0, 0.0));
    core->params.post_goal_settle_enabled = true;
    core->params.post_goal_min_settle = 1.0;
    const FrontierLike frontier{{6.0, 6.0}, {6.0, 6.0}, 10};
    ASSERT_TRUE(tag_mode ? core->send_selected_frontier_goal(
        frontier, make_pose(4.0, 4.0, 0.0), "ONLINE_SELECTED", "lifecycle") :
      core->send_frontier_goal({frontier}, make_pose(4.0, 4.0, 0.0), "lifecycle", false));
    ASSERT_TRUE(capture->dispatched);
    const int dispatch_id = core->current_dispatch_id;
    auto handle = std::make_shared<TestGoalHandle>();
    core->goal_response_callback(dispatch_id, handle, true, "");
    core->get_result_callback(
      dispatch_id, action_msgs::msg::GoalStatus::STATUS_SUCCEEDED, 0, "");
    EXPECT_FALSE(core->goal_in_progress);
    EXPECT_TRUE(core->post_goal_settle_active);
    EXPECT_FALSE(core->tag_ch2_navigation_opportunity_active_);
  }
}
}  // namespace
}  // namespace frontier_exploration_ros2
