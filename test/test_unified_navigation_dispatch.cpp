#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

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
  g.info.width = static_cast<uint32_t>(width); g.info.height = static_cast<uint32_t>(height);
  g.info.resolution = 1.0; g.info.origin.orientation.w = 1.0;
  g.data.assign(static_cast<std::size_t>(width * height), value);
  return g;
}

struct DispatchCapture {GoalDispatchRequest request; bool dispatched{false};};

std::unique_ptr<FrontierExplorerCore> make_core(
  bool tag_mode, const std::shared_ptr<DispatchCapture> & capture,
  FrontierSequence & selected, geometry_msgs::msg::Pose current)
{
  FrontierExplorerCoreParams params;
  params.tag_ch2_decision_mode = tag_mode ? "tag_ch2_refinement" : "original_mrtsp";
  params.frontier_selection_min_distance = 0.0;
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
}  // namespace
}  // namespace frontier_exploration_ros2
