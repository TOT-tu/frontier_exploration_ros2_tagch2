#!/usr/bin/env python3

"""Passive recorder for TAG_CH2 post-suppression frontier batches."""

import csv
import json
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node

from frontier_exploration_ros2.msg import TagCh2FrontierBatch


EVENT_NAMES = {
    TagCh2FrontierBatch.EVENT_NORMAL_SELECTION: "NORMAL_SELECTION",
    TagCh2FrontierBatch.EVENT_ESCAPE_SELECTION: "ESCAPE_SELECTION",
    TagCh2FrontierBatch.EVENT_PREEMPTION_RESELECTION: "PREEMPTION_RESELECTION",
    TagCh2FrontierBatch.EVENT_SUPPRESSION_CLEARED_RESELECTION:
        "SUPPRESSION_CLEARED_RESELECTION",
}
OUTCOME_NAMES = {
    TagCh2FrontierBatch.OUTCOME_CANDIDATES_AVAILABLE: "CANDIDATES_AVAILABLE",
    TagCh2FrontierBatch.OUTCOME_NO_CANDIDATES: "NO_CANDIDATES",
    TagCh2FrontierBatch.OUTCOME_ALL_SUPPRESSED: "ALL_SUPPRESSED",
}


class CandidateExportRecorder(Node):
    def __init__(self) -> None:
        super().__init__("tag_ch2_candidate_export_recorder")
        self.declare_parameter("topic", "/explore/tag_ch2/frontier_batch")
        self.declare_parameter("batch_limit", 2)
        self.declare_parameter("timeout_s", 30.0)
        self.declare_parameter("output_directory", "/tmp/tag_ch2_b2_2_3_a_evidence")
        self.topic = str(self.get_parameter("topic").value)
        self.batch_limit = max(1, int(self.get_parameter("batch_limit").value))
        self.timeout_s = float(self.get_parameter("timeout_s").value)
        self.output_directory = Path(str(self.get_parameter("output_directory").value))
        if not self.topic or self.timeout_s <= 0.0:
            raise ValueError("topic must be non-empty and timeout_s must be positive")
        self.output_directory.mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.batches = []
        self.rows = []
        qos = rclpy.qos.QoSProfile(
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.QoSDurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            TagCh2FrontierBatch, self.topic, self._receive, qos
        )
        self.timer = self.create_timer(0.25, self._check_timeout)
        self.completed = False
        self.passed = False
        self.get_logger().info(
            f"passive candidate recorder ready on '{self.topic}', batch_limit={self.batch_limit}"
        )

    def _receive(self, message: TagCh2FrontierBatch) -> None:
        if self.completed:
            return
        event = EVENT_NAMES.get(message.event_type, f"UNKNOWN_{message.event_type}")
        outcome = OUTCOME_NAMES.get(message.outcome, f"UNKNOWN_{message.outcome}")
        batch = {
            "schema_version": int(message.schema_version),
            "source_revision": message.source_revision,
            "source_kind": message.source_kind,
            "session_id": message.session_id,
            "batch_id": int(message.batch_id),
            "event": event,
            "outcome": outcome,
            "generated_at_ns": int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec),
            "suppression_filter_executed": bool(message.suppression_filter_executed),
            "suppression_enabled": bool(message.suppression_enabled),
            "suppression_runtime_active": bool(message.suppression_runtime_active),
            "candidates_before_suppression": int(message.candidates_before_suppression),
            "candidates_after_suppression": int(message.candidates_after_suppression),
            "map_generation": int(message.map_generation),
            "decision_map_generation": int(message.decision_map_generation),
            "costmap_generation": int(message.costmap_generation),
            "local_costmap_generation": int(message.local_costmap_generation),
            "robot_map_cell": [message.robot_map_cell_x, message.robot_map_cell_y],
            "search_min_goal_distance": message.search_min_goal_distance,
            "robot_pose": [
                message.robot_pose.position.x,
                message.robot_pose.position.y,
                message.robot_pose.orientation.z,
                message.robot_pose.orientation.w,
            ],
            "robot_pose_stamp_ns": int(message.robot_pose_stamp.sec) * 1_000_000_000
            + int(message.robot_pose_stamp.nanosec),
            "robot_pose_source": message.robot_pose_source,
            "parameter_schema_version": int(message.parameters.schema_version),
            "parameter_fingerprint_fnv1a64": int(message.parameters.fingerprint_fnv1a64),
            "candidate_count": len(message.candidates),
        }
        self.batches.append(batch)
        for candidate in message.candidates:
            self.rows.append(
                {
                    "evidence": "REAL_ROS_VERIFIED",
                    **batch,
                    "robot_map_cell": f"{message.robot_map_cell_x}:{message.robot_map_cell_y}",
                    "robot_pose": f"{message.robot_pose.position.x}:{message.robot_pose.position.y}:"
                    f"{message.robot_pose.orientation.z}:{message.robot_pose.orientation.w}",
                    "source_index": int(candidate.source_index),
                    "pre_suppression_source_index": int(
                        candidate.pre_suppression_source_index
                    ),
                    "centroid_x": candidate.centroid.x,
                    "centroid_y": candidate.centroid.y,
                    "center_x": candidate.center_point.x,
                    "center_y": candidate.center_point.y,
                    "center_cell_x": candidate.center_cell_x,
                    "center_cell_y": candidate.center_cell_y,
                    "start_world_x": candidate.start_world_point.x,
                    "start_world_y": candidate.start_world_point.y,
                    "start_cell_x": candidate.start_cell_x,
                    "start_cell_y": candidate.start_cell_y,
                    "goal_present": bool(candidate.has_goal_point),
                    "goal_x": candidate.goal_point.x if candidate.has_goal_point else "",
                    "goal_y": candidate.goal_point.y if candidate.has_goal_point else "",
                    "frontier_size": candidate.size,
                    "visible_bounds_present": bool(candidate.has_visible_reveal_bounds),
                    "visible_min_x": candidate.visible_min_x
                    if candidate.has_visible_reveal_bounds else "",
                    "visible_min_y": candidate.visible_min_y
                    if candidate.has_visible_reveal_bounds else "",
                    "visible_max_x": candidate.visible_max_x
                    if candidate.has_visible_reveal_bounds else "",
                    "visible_max_y": candidate.visible_max_y
                    if candidate.has_visible_reveal_bounds else "",
                    "robot_center_distance_present": bool(
                        candidate.has_robot_center_distance_m
                    ),
                    "robot_center_distance_m": candidate.robot_center_distance_m
                    if candidate.has_robot_center_distance_m else "",
                }
            )
        self.get_logger().info(
            f"recorded batch={message.batch_id} event={event} outcome={outcome} "
            f"candidates={len(message.candidates)}"
        )
        if len(self.batches) >= self.batch_limit:
            self._finish(True, "batch limit reached")

    def _check_timeout(self) -> None:
        if not self.completed and time.monotonic() - self.started >= self.timeout_s:
            self._finish(False, "timeout before batch limit")

    def _finish(self, passed: bool, reason: str) -> None:
        if self.completed:
            return
        self.completed = True
        self.passed = passed
        csv_path = self.output_directory / "TAG_CH2_B2_2_3_A_REAL_BATCHES.csv"
        if self.rows:
            with csv_path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.rows[0].keys()))
                writer.writeheader()
                writer.writerows(self.rows)
        else:
            csv_path.write_text("evidence\n", encoding="utf-8")
        summary = {
            "evidence": "REAL_ROS_VERIFIED" if passed else "NOT_VERIFIED",
            "passed": passed,
            "reason": reason,
            "topic": self.topic,
            "requested_batches": self.batch_limit,
            "recorded_batches": len(self.batches),
            "candidate_rows": len(self.rows),
            "all_from_main_post_suppression": bool(self.batches)
            and all(
                batch["source_kind"] == "MAIN_FRONTIER_EXPLORER_POST_SUPPRESSION"
                and batch["suppression_filter_executed"]
                for batch in self.batches
            ),
            "source_revisions": sorted(
                {batch["source_revision"] for batch in self.batches}
            ),
            "sessions": sorted({batch["session_id"] for batch in self.batches}),
            "batches": self.batches,
        }
        summary_path = self.output_directory / "TAG_CH2_B2_2_3_A_REAL_SUMMARY.json"
        summary_path.write_text(
            json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        self.get_logger().info(f"recorder completed: passed={passed}, reason={reason}")
        rclpy.shutdown()


def main() -> None:
    rclpy.init()
    try:
        node = CandidateExportRecorder()
        rclpy.spin(node)
        passed = node.passed
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        raise SystemExit(0 if passed else 2)
    except Exception as error:  # noqa: BLE001 - diagnostic must report any startup failure.
        if rclpy.ok():
            rclpy.shutdown()
        print(f"tag_ch2_candidate_export_recorder: {error}", file=sys.stderr)
        raise SystemExit(1) from error


if __name__ == "__main__":
    main()
