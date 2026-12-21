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

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "frontier_exploration_ros2/srv/control_exploration.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_frontier_batch.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_decision_request.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_decision_result.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_decision_cancel.hpp"
#include "frontier_exploration_ros2/qos_utils.hpp"
#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{

class FrontierExplorerNodeTestAccess;

// ROS 2 wiring layer for FrontierExplorerCore (subscriptions, actions, worker queue, diagnostics).
class FrontierExplorerNode : public rclcpp::Node
{
public:
  explicit FrontierExplorerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~FrontierExplorerNode() override;
  bool hasActiveExplorationSubscriptions() const;
  bool hasControlService() const;
  bool quitRequested() const;

private:
  friend class FrontierExplorerNodeTestAccess;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void localCostmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void publishCompletionEvent();
  bool publishEpisodeBoundaryEvent(
    const std::string & event, std::optional<int> dispatch_id = std::nullopt,
    const std::string & goal_uuid = {}, std::optional<int> terminal_status = std::nullopt);

  std::optional<geometry_msgs::msg::Pose> getCurrentPose();
  void publishFrontierMarkers(const FrontierSequence & frontiers);
  void publishSelectedFrontierPose(const geometry_msgs::msg::PoseStamped & pose);
  void publishOptimizedMap(const nav_msgs::msg::OccupancyGrid & map_msg);
  void publishCandidateBatch(const FrontierDecisionBatchObservation & observation);
  bool requestTagCh2Decision(
    std::uint64_t decision_id, const geometry_msgs::msg::Pose & pose,
    const FrontierSequence & sequence);
  void receiveTagCh2DecisionResult(
    const msg::TagCh2DecisionResult::ConstSharedPtr message);
  void publishTagCh2DecisionCancel(std::uint8_t reason, const std::string & detail);
  bool frontierMapOptimizationEnabled() const;
  bool debugOutputsEnabled() const;
  void ensureMapProcessingTimer();
  void resetMapProcessingCalibrationWindow();
  bool maybeFinalizeMapProcessingRateEstimate();

  void dispatchGoalRequest(const GoalDispatchRequest & request);
  void createMapSubscription(rclcpp::DurabilityPolicy map_durability);
  void mapAutodetectTimeoutCallback();
  void logMapAutodetectStart(rclcpp::DurabilityPolicy selected_durability);
  void logMapAutodetectSwitch(rclcpp::DurabilityPolicy selected_durability);
  void logMapAutodetectComplete(
    const std::string & result,
    rclcpp::DurabilityPolicy selected_durability);
  double mapAutodetectElapsedSeconds() const;
  void mapProcessingTimerCallback();
  void suppressionWatchdogCallback();
  void controlTimerCallback();
  void stopCompletionPollCallback();
  void deferredShutdownCallback();
  void handleControlRequest(
    const std::shared_ptr<srv::ControlExploration::Request> request,
    std::shared_ptr<srv::ControlExploration::Response> response);
  void startExplorationRuntime();
  void requestStopExplorationRuntime(bool quit_after_stop, const std::string & reason);
  void enterColdIdle();
  void ensureWatchdogTimer();
  void ensureControlTimerCanceled();
  void ensureStopCompletionTimerCanceled();
  void ensureDeferredShutdownTimerCanceled();
  void scheduleControlRequest(
    uint8_t action,
    double delay_seconds,
    bool quit_after_stop);
  uint8_t controlState() const;
  std::string controlStateMessage() const;
  void publishControlState(const std::string & reason);
  static int mapResultCodeToGoalStatus(rclcpp_action::ResultCode code);

  FrontierExplorerCoreParams params_;
  std::unique_ptr<FrontierExplorerCore> core_;
  struct CompletionEventConfig
  {
    bool enabled{false};
    // A transient-local Empty message keeps the event transport generic and cheap.
    std::string topic{"exploration_complete"};
  } completion_event_config_;

  // Parsed QoS policy and startup autodetect configuration.
  TopicQosProfiles topic_qos_profiles_;
  bool autostart_{true};
  bool control_service_enabled_{true};
  bool map_qos_autodetect_on_startup_{false};
  double map_qos_autodetect_timeout_s_{2.0};

  enum class RuntimeState
  {
    COLD_IDLE,
    RUNNING,
    STOPPING,
    SHUTDOWN_PENDING,
  };

  struct ScheduledControlRequest
  {
    uint8_t action{srv::ControlExploration::Request::ACTION_START};
    bool quit_after_stop{false};
  };

  // ROS interfaces.
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_to_pose_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Service<srv::ControlExploration>::SharedPtr control_service_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr completion_event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr episode_boundary_event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_state_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr selected_frontier_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr optimized_map_pub_;
  rclcpp::Publisher<msg::TagCh2FrontierBatch>::SharedPtr candidate_export_pub_;
  rclcpp::Publisher<msg::TagCh2DecisionRequest>::SharedPtr tag_ch2_decision_request_pub_;
  rclcpp::Publisher<msg::TagCh2DecisionCancel>::SharedPtr tag_ch2_decision_cancel_pub_;
  rclcpp::Subscription<msg::TagCh2DecisionResult>::SharedPtr tag_ch2_decision_result_sub_;
  std::optional<msg::TagCh2FrontierBatch> latest_tag_ch2_batch_;
  std::vector<std::uint32_t> latest_tag_ch2_source_indices_;
  bool candidate_export_enabled_{false};
  std::string candidate_export_topic_{"explore/tag_ch2/frontier_batch"};
  std::size_t candidate_export_qos_depth_{10U};
  std::size_t tag_ch2_max_decision_requests_{15U};
  std::size_t tag_ch2_decision_request_count_{0U};
  std::size_t tag_ch2_max_navigate_submissions_{10U};
  std::size_t navigate_submission_count_{0U};
  bool tag_ch2_legacy_decision_path_enabled_{false};
  std::unordered_map<int, std::string> navigate_goal_uuid_by_dispatch_;

  // Subscriptions and timers.
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_sub_;
  rclcpp::TimerBase::SharedPtr map_autodetect_timer_;
  rclcpp::TimerBase::SharedPtr map_processing_timer_;
  rclcpp::TimerBase::SharedPtr suppression_watchdog_timer_;
  rclcpp::TimerBase::SharedPtr endpoint_watchdog_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr stop_completion_timer_;
  rclcpp::TimerBase::SharedPtr deferred_shutdown_timer_;
  uint64_t recovery_generation_{0};
  rclcpp::TimerBase::SharedPtr tag_ch2_recovery_timer_;
  std::optional<ScheduledControlRequest> scheduled_control_request_;
  bool pending_quit_after_stop_{false};
  bool quit_requested_{false};
  RuntimeState runtime_state_{RuntimeState::COLD_IDLE};
  bool suppression_activation_logged_{false};
  std::optional<std::chrono::steady_clock::time_point> suppression_activation_at_;

  // Startup-only map QoS autodetect state.
  std::mutex map_autodetect_mutex_;
  std::mutex pending_map_mutex_;
  bool map_received_once_{false};
  bool map_autodetect_complete_logged_{false};
  std::chrono::steady_clock::time_point map_autodetect_started_at_;
  std::optional<MapQosStartupAutodetect> map_qos_autodetect_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_pending_map_msg_;
  bool pending_map_update_{false};
  std::optional<double> effective_map_processing_rate_hz_;
  std::optional<std::chrono::steady_clock::time_point> last_map_arrival_at_;
  std::vector<double> startup_map_interval_samples_s_;

  // Completion can be observed multiple times while the frontier set stays empty.
  bool completion_event_published_{false};
  bool episode_frontier_exhausted_published_{false};
  bool episode_observation_enabled_{false};
  std::string episode_observation_id_;
  std::uint64_t episode_event_seq_{0U};

  // TF warning throttling state to avoid log spam.
  std::optional<int64_t> last_tf_warning_time_ns_;
  std::optional<FrontierRobotPoseMetadata> last_robot_pose_metadata_;
  double tf_warning_throttle_seconds_{5.0};
};

}  // namespace frontier_exploration_ros2
