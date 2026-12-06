#include <gtest/gtest.h>

#include <string>
#include <chrono>
#include <cmath>
#include <iostream>

#include "frontier_exploration_ros2/frontier_selection_policy.hpp"
#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{
namespace
{

FrontierCandidate candidate(double x)
{
  return FrontierCandidate{{x, 0.0}, {x, 0.0}, 5};
}

FrontierSelectionContext context()
{
  FrontierSelectionContext result;
  result.identity.session_id = "test";
  result.identity.snapshot_generation = 7U;
  result.identity.request_id = 11U;
  result.robot_pose.orientation.w = 1.0;
  auto snapshot = std::make_shared<FrontierSnapshot>();
  snapshot->frontiers = {candidate(1.0), candidate(2.0)};
  result.frontier_snapshot = std::move(snapshot);
  return result;
}

TEST(FrontierSelectionPolicy, NativeDelegatesFrozenSnapshotExactlyOnce)
{
  int selector_calls = 0;
  FrontierSequence received;
  NativeMrtspPolicy policy([&](const FrontierSequence & input, const auto &) {
    ++selector_calls;
    received = input;
    return FrontierSequence{input.front()};
  });
  PolicySelectionResult output;
  policy.request_selection(context(), [&](PolicySelectionResult result) {
    output = std::move(result);
  });
  ASSERT_EQ(selector_calls, 1);
  ASSERT_TRUE(output.accepted);
  ASSERT_EQ(output.status, "SELECTED");
  ASSERT_EQ(received.size(), 2U);
  ASSERT_EQ(output.ordered_frontiers.size(), 1U);
  EXPECT_EQ(output.identity.request_id, 11U);
}

TEST(FrontierSelectionPolicy, TagBridgeCompletesAndRejectsLateResult)
{
  std::uint64_t requested_id = 0U;
  TagCh2SelectionPolicy policy([&](std::uint64_t id, const auto &, const auto & frontiers) {
    requested_id = id;
    return frontiers.size() == 2U;
  });
  int completions = 0;
  policy.request_selection(context(), [&](PolicySelectionResult result) {
    ++completions;
    EXPECT_TRUE(result.accepted);
    EXPECT_EQ(result.status, "ONLINE_SELECTED");
    ASSERT_TRUE(result.selected_source_index.has_value());
    EXPECT_EQ(*result.selected_source_index, 1U);
    EXPECT_EQ(result.ordered_frontiers.front().centroid.first, 2.0);
  });
  ASSERT_EQ(requested_id, 11U);
  EXPECT_TRUE(policy.complete_selection(11U, 1U, "ONLINE_SELECTED", "verified"));
  EXPECT_FALSE(policy.complete_selection(11U, 1U, "ONLINE_SELECTED", "late"));
  EXPECT_EQ(completions, 1);
}

TEST(FrontierSelectionPolicy, CancellationSuppressesLateCompletion)
{
  TagCh2SelectionPolicy policy([](std::uint64_t, const auto &, const auto &) { return true; });
  int callback_count = 0;
  auto request = context();
  policy.request_selection(std::move(request), [&](PolicySelectionResult) { ++callback_count; });
  SelectionIdentity identity = context().identity;
  policy.cancel_selection(identity);
  EXPECT_FALSE(policy.complete_selection(identity.request_id, 0U, "ONLINE_SELECTED", "late"));
  EXPECT_EQ(callback_count, 0);
}

TEST(FrontierSelectionPolicy, ExplicitSequenceIndexIsIndependentFromSourceIndex)
{
  TagCh2SelectionPolicy policy([](std::uint64_t, const auto &, const auto &) { return true; });
  PolicySelectionResult output;
  policy.request_selection(context(), [&](PolicySelectionResult result) {
    output = std::move(result);
  });
  EXPECT_TRUE(policy.complete_selection(
    11U, 77U, "ONLINE_SELECTED", "mapped", std::nullopt, std::optional<std::uint32_t>{1U}));
  ASSERT_TRUE(output.selected_sequence_index.has_value());
  EXPECT_EQ(*output.selected_sequence_index, 1U);
  ASSERT_TRUE(output.selected_source_index.has_value());
  EXPECT_EQ(*output.selected_source_index, 77U);
  ASSERT_EQ(output.ordered_frontiers.size(), 1U);
  EXPECT_DOUBLE_EQ(output.ordered_frontiers.front().centroid.first, 2.0);
}

TEST(FrontierSelectionPolicy, ProductionSelectionTimingK4AndK8)
{
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.debug_outputs_enabled = []() {return false;};
  callbacks.log_debug = [](const std::string &) {};
  FrontierExplorerCoreParams timing_params;
  timing_params.dp_solver_candidate_limit = 8U;
  timing_params.dp_planning_horizon = 4U;
  FrontierExplorerCore core(timing_params, callbacks);
  auto measure_native = [&](std::size_t count) {
    FrontierSequence candidates;
    for (std::size_t i = 0; i < count; ++i) {
      candidates.push_back(candidate(1.0 + static_cast<double>(i)));
    }
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    const auto started = std::chrono::steady_clock::now();
    FrontierSequence selected;
    for (int repeat = 0; repeat < 3; ++repeat) {
      selected = core.build_mrtsp_frontier_sequence(candidates, pose);
    }
    const auto elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    EXPECT_GT(selected.size(), 0U);
    EXPECT_LE(selected.size(), count);
    return elapsed / 3.0;
  };
  const double k4_ms = measure_native(4U);
  const double k8_ms = measure_native(8U);
  auto measure_bridge = [](auto & policy) {
    const auto started = std::chrono::steady_clock::now();
    for (std::uint64_t id = 1U; id <= 20U; ++id) {
      auto request = context();
      request.identity.request_id = id;
      policy.request_selection(std::move(request), [](PolicySelectionResult) {});
      EXPECT_TRUE(policy.complete_selection(id, 0U, "ONLINE_SELECTED", "timed"));
    }
    return std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count() / 20.0;
  };
  HeuristicDpPolicy heuristic([](std::uint64_t, const auto &, const auto &) {return true;});
  RiskSensitiveRefinementPolicy ours([](std::uint64_t, const auto &, const auto &) {return true;});
  const double heuristic_ms = measure_bridge(heuristic);
  const double ours_ms = measure_bridge(ours);
  std::cout << "selection_timing_ms K4=" << k4_ms << " K8=" << k8_ms <<
    " heuristic_bridge=" << heuristic_ms << " ours_bridge=" << ours_ms << '\n';
  EXPECT_TRUE(std::isfinite(k4_ms));
  EXPECT_TRUE(std::isfinite(k8_ms));
  EXPECT_TRUE(std::isfinite(heuristic_ms));
  EXPECT_TRUE(std::isfinite(ours_ms));
}

TEST(FrontierSelectionPolicy, InvalidIdentityNeverCallsSelector)
{
  int calls = 0;
  NativeMrtspPolicy policy([&](const FrontierSequence &, const auto &) {
    ++calls;
    return FrontierSequence{};
  });
  auto invalid = context();
  invalid.identity.request_id = 0U;
  PolicySelectionResult output;
  policy.request_selection(std::move(invalid), [&](PolicySelectionResult result) {
    output = std::move(result);
  });
  EXPECT_EQ(calls, 0);
  EXPECT_EQ(output.status, "REJECTED");
  EXPECT_EQ(output.reason, "INVALID_SELECTION_CONTEXT");
}

TEST(FrontierSelectionPolicy, StrategyAdaptersPreserveExternalCompletionContract)
{
  std::uint64_t heuristic_id = 0U;
  HeuristicDpPolicy heuristic([&](std::uint64_t id, const auto &, const auto &) {
    heuristic_id = id;
    return true;
  });
  bool heuristic_completed = false;
  heuristic.request_selection(context(), [&](PolicySelectionResult result) {
    heuristic_completed = result.accepted;
    EXPECT_NE(result.identity.session_id, "");
  });
  ASSERT_EQ(heuristic_id, 11U);
  EXPECT_TRUE(heuristic.complete_selection(11U, 0U, "ONLINE_SELECTED", "zero-query"));
  EXPECT_TRUE(heuristic_completed);

  std::uint64_t ours_id = 0U;
  RiskSensitiveRefinementPolicy ours([&](std::uint64_t id, const auto &, const auto &) {
    ours_id = id;
    return true;
  });
  bool ours_completed = false;
  ours.request_selection(context(), [&](PolicySelectionResult result) {
    ours_completed = result.accepted;
  });
  ASSERT_EQ(ours_id, 11U);
  EXPECT_TRUE(ours.complete_selection(11U, 1U, "ONLINE_SELECTED", "two-stage"));
  EXPECT_TRUE(ours_completed);
}

}  // namespace
}  // namespace frontier_exploration_ros2
