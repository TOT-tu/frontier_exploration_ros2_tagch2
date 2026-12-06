/*
Copyright 2026 Mert Güler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
*/

#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_set>
#include <unordered_map>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "frontier_exploration_ros2/frontier_types.hpp"

namespace frontier_exploration_ros2
{

enum class SelectionTrigger
{
  INITIAL_SELECTION,
  POST_GOAL_TERMINAL,
  PREEMPTION_RESELECTION,
  ESCAPE_SELECTION,
  BLOCKED_GOAL_RESELECTION,
  SUPPRESSION_RECOVERY,
};

struct SelectionIdentity
{
  std::string session_id;
  std::uint64_t navigation_opportunity_id{0};
  std::uint64_t candidate_batch_id{0};
  std::uint64_t decision_attempt_id{0};
  std::uint64_t snapshot_generation{0};
  std::uint64_t request_id{0};

  bool valid() const noexcept
  {
    return request_id != 0U && snapshot_generation != 0U;
  }

  bool operator==(const SelectionIdentity & other) const noexcept
  {
    return session_id == other.session_id &&
           navigation_opportunity_id == other.navigation_opportunity_id &&
           candidate_batch_id == other.candidate_batch_id &&
           decision_attempt_id == other.decision_attempt_id &&
           snapshot_generation == other.snapshot_generation &&
           request_id == other.request_id;
  }
};

struct FrontierSelectionContext
{
  SelectionIdentity identity;
  geometry_msgs::msg::Pose robot_pose;
  std::shared_ptr<const FrontierSnapshot> frontier_snapshot;
  std::shared_ptr<const OccupancyGrid2d> map_snapshot;
  std::shared_ptr<const OccupancyGrid2d> costmap_snapshot;
  std::shared_ptr<const OccupancyGrid2d> local_costmap_snapshot;
  SelectionTrigger trigger{SelectionTrigger::INITIAL_SELECTION};
  std::string parameter_identity;
};

struct PolicySelectionResult
{
  SelectionIdentity identity;
  bool accepted{false};
  std::optional<std::uint32_t> selected_sequence_index;
  std::optional<std::uint32_t> selected_source_index;
  std::optional<geometry_msgs::msg::PoseStamped> selected_goal;
  FrontierSequence ordered_frontiers;
  std::string status;
  std::string reason;
};

using SelectionCompletionCallback = std::function<void(PolicySelectionResult)>;

class IFrontierSelectionPolicy
{
public:
  virtual ~IFrontierSelectionPolicy() = default;

  virtual void request_selection(
    FrontierSelectionContext context,
    SelectionCompletionCallback callback) = 0;

  virtual void cancel_selection(const SelectionIdentity & identity) = 0;

  // Optional completion hook for externally computed asynchronous policies.
  // Synchronous policies return false and need no external completion.
  virtual bool complete_selection(
    std::uint64_t, std::uint32_t, const std::string &, const std::string &,
    const std::optional<geometry_msgs::msg::PoseStamped> & = std::nullopt,
    const std::optional<std::uint32_t> & = std::nullopt)
  {
    return false;
  }
};

// Adapter for the already-tested native MRTSP implementation. It deliberately
// delegates ordering to the existing core function instead of reimplementing
// its cost matrix or bounded DP solver.
class NativeMrtspPolicy final : public IFrontierSelectionPolicy
{
public:
  using Selector = std::function<FrontierSequence(
    const FrontierSequence &, const geometry_msgs::msg::Pose &)>;

  explicit NativeMrtspPolicy(Selector selector)
  : selector_(std::move(selector))
  {
  }

  void request_selection(
    FrontierSelectionContext context,
    SelectionCompletionCallback callback) override
  {
    if (!callback) {
      return;
    }
    PolicySelectionResult result;
    result.identity = context.identity;
    if (!context.identity.valid() || !context.frontier_snapshot || !selector_) {
      result.status = "REJECTED";
      result.reason = "INVALID_SELECTION_CONTEXT";
      callback(std::move(result));
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (cancelled_.erase(context.identity.request_id) != 0U) {
        result.status = "CANCELED";
        result.reason = "SELECTION_CANCELED_BEFORE_EXECUTION";
        callback(std::move(result));
        return;
      }
    }
    result.ordered_frontiers = selector_(context.frontier_snapshot->frontiers, context.robot_pose);
    if (result.ordered_frontiers.empty()) {
      result.status = "NO_SELECTION";
      result.reason = "EMPTY_NATIVE_MRTSP_SEQUENCE";
      callback(std::move(result));
      return;
    }
    result.accepted = true;
    result.selected_source_index = 0U;
    result.status = "SELECTED";
    result.reason = "NATIVE_MRTSP";
    callback(std::move(result));
  }

  void cancel_selection(const SelectionIdentity & identity) override
  {
    if (identity.request_id == 0U) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    cancelled_.insert(identity.request_id);
  }

private:
  Selector selector_;
  std::mutex mutex_;
  std::unordered_set<std::uint64_t> cancelled_;
};

// Thin asynchronous bridge for the existing TAG_CH2 decision transport.  The
// bridge owns only selection callbacks and identities; the ROS node remains the
// transport owner and the Explorer remains the goal/lifecycle owner.
class TagCh2SelectionPolicy final : public IFrontierSelectionPolicy
{
public:
  using Requester = std::function<bool(
    std::uint64_t, const geometry_msgs::msg::Pose &, const FrontierSequence &)>;

  explicit TagCh2SelectionPolicy(Requester requester)
  : requester_(std::move(requester))
  {
  }

  void request_selection(
    FrontierSelectionContext context,
    SelectionCompletionCallback callback) override
  {
    PolicySelectionResult rejected;
    rejected.identity = context.identity;
    if (!callback || !context.identity.valid() || !context.frontier_snapshot || !requester_) {
      if (callback) {
        rejected.status = "REJECTED";
        rejected.reason = "INVALID_SELECTION_CONTEXT";
        callback(std::move(rejected));
      }
      return;
    }
    const auto request_id = context.identity.request_id;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_[request_id] = Pending{std::move(context), std::move(callback)};
    }
    if (!requester_(request_id, pending_pose(request_id), pending_frontiers(request_id))) {
      Pending pending;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = pending_.find(request_id);
        if (it != pending_.end()) {
          pending = std::move(it->second);
          pending_.erase(it);
        }
      }
      rejected.status = "REJECTED";
      rejected.reason = "DECISION_REQUEST_NOT_ACCEPTED";
      rejected.identity = pending.context.identity;
      if (pending.callback) {
        pending.callback(std::move(rejected));
      }
      return;
    }
  }

  void cancel_selection(const SelectionIdentity & identity) override
  {
    cancel_selection_by_id(identity.request_id);
  }

  bool complete_selection(
    std::uint64_t request_id, std::uint32_t selected_source_index,
    const std::string & status, const std::string & reason,
    const std::optional<geometry_msgs::msg::PoseStamped> & selected_goal = std::nullopt,
    const std::optional<std::uint32_t> & selected_sequence_index = std::nullopt)
  {
    Pending pending;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = pending_.find(request_id);
      if (it == pending_.end()) {
        return false;
      }
      pending = std::move(it->second);
      pending_.erase(it);
    }
    PolicySelectionResult result;
    result.identity = pending.context.identity;
    result.status = status;
    result.reason = reason;
    result.selected_sequence_index = selected_sequence_index;
    result.selected_source_index = selected_source_index;
    result.selected_goal = selected_goal;
    std::optional<std::size_t> sequence_index;
    if (result.selected_sequence_index.has_value() &&
      *result.selected_sequence_index < pending.context.frontier_snapshot->frontiers.size()) {
      // The ROS result carries both identities.  The node validates that the
      // source index belongs to the frozen exported batch; the policy only
      // maps the separately supplied sequence index into its filtered pool.
      sequence_index = *result.selected_sequence_index;
    } else if (!result.selected_sequence_index.has_value() &&
      selected_source_index < pending.context.frontier_snapshot->frontiers.size()) {
      // Compatibility for direct offline callers whose source and sequence
      // indices intentionally coincide.
      sequence_index = selected_source_index;
      result.selected_sequence_index = selected_source_index;
    }
    if (sequence_index.has_value()) {
      result.ordered_frontiers.push_back(
        pending.context.frontier_snapshot->frontiers[*sequence_index]);
      result.accepted = (status == "ONLINE_SELECTED" || status == "FALLBACK_SELECTED");
    } else {
      result.status = "REJECTED";
      result.reason = "SELECTED_SOURCE_INDEX_OUT_OF_RANGE";
    }
    pending.callback(std::move(result));
    return true;
  }

private:
  struct Pending
  {
    FrontierSelectionContext context;
    SelectionCompletionCallback callback;
  };

  geometry_msgs::msg::Pose pending_pose(std::uint64_t request_id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return pending_.at(request_id).context.robot_pose;
  }

  FrontierSequence pending_frontiers(std::uint64_t request_id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return pending_.at(request_id).context.frontier_snapshot->frontiers;
  }

  void cancel_selection_by_id(std::uint64_t request_id)
  {
    if (request_id == 0U) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.erase(request_id);
  }

  Requester requester_;
  std::mutex mutex_;
  std::unordered_map<std::uint64_t, Pending> pending_;
};

// Strategy-labelled adapters share the same transport bridge.  The algorithm
// implementation remains in tag_ch2_path_refinement; these adapters only bind
// an explicit strategy identity and budget contract to the frozen request.
class HeuristicDpPolicy final : public IFrontierSelectionPolicy
{
public:
  explicit HeuristicDpPolicy(TagCh2SelectionPolicy::Requester requester)
  : bridge_(std::move(requester)) {}

  void request_selection(FrontierSelectionContext context,
    SelectionCompletionCallback callback) override
  {
    context.parameter_identity = "HEURISTIC_DP_BQ0:" + context.parameter_identity;
    bridge_.request_selection(std::move(context), std::move(callback));
  }

  void cancel_selection(const SelectionIdentity & identity) override
  {
    bridge_.cancel_selection(identity);
  }

  bool complete_selection(std::uint64_t request_id, std::uint32_t source_index,
    const std::string & status, const std::string & reason,
    const std::optional<geometry_msgs::msg::PoseStamped> & goal = std::nullopt,
    const std::optional<std::uint32_t> & sequence_index = std::nullopt)
  {
    return bridge_.complete_selection(request_id, source_index, status, reason, goal, sequence_index);
  }

private:
  TagCh2SelectionPolicy bridge_;
};

class RiskSensitiveRefinementPolicy final : public IFrontierSelectionPolicy
{
public:
  explicit RiskSensitiveRefinementPolicy(TagCh2SelectionPolicy::Requester requester)
  : bridge_(std::move(requester)) {}

  void request_selection(FrontierSelectionContext context,
    SelectionCompletionCallback callback) override
  {
    context.parameter_identity = "TWO_STAGE_OURS_BQ3:" + context.parameter_identity;
    bridge_.request_selection(std::move(context), std::move(callback));
  }

  void cancel_selection(const SelectionIdentity & identity) override
  {
    bridge_.cancel_selection(identity);
  }

  bool complete_selection(std::uint64_t request_id, std::uint32_t source_index,
    const std::string & status, const std::string & reason,
    const std::optional<geometry_msgs::msg::PoseStamped> & goal = std::nullopt,
    const std::optional<std::uint32_t> & sequence_index = std::nullopt)
  {
    return bridge_.complete_selection(request_id, source_index, status, reason, goal, sequence_index);
  }

private:
  TagCh2SelectionPolicy bridge_;
};

}  // namespace frontier_exploration_ros2
