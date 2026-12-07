#!/usr/bin/env python3
"""Exercise the installed production launch parameter typing without Gazebo."""

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import time
import unittest


class FrontierExplorerLaunchParameterTypesTest(unittest.TestCase):
    IDS = ("20261207203854", "E2-HEURISTIC-001", "000123", "true", "false", "123.45")

    @classmethod
    def setUpClass(cls) -> None:
        prefix = subprocess.check_output(
            ["ros2", "pkg", "prefix", "frontier_exploration_ros2"], text=True
        ).strip()
        cls.params_file = str(Path(prefix) / "share" / "frontier_exploration_ros2" / "config" / "params.yaml")

    def launch_and_read(self, episode_id: str) -> dict[str, str]:
        command = [
            "ros2", "launch", "frontier_exploration_ros2", "frontier_explorer.launch.py",
            f"params_file:={self.params_file}",
            "use_sim_time:=true",
            "autostart:=false",
            "control_service_enabled:=true",
            "episode_boundary_observation_enabled:=true",
            f"episode_boundary_episode_id:={episode_id}",
        ]
        env = os.environ.copy()
        env["ROS_LOCALHOST_ONLY"] = "0"
        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
            env=env,
        )
        try:
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                node_list = subprocess.run(
                    ["ros2", "node", "list"], capture_output=True, text=True, timeout=3
                ).stdout.splitlines()
                if "/frontier_explorer" in node_list:
                    break
                if process.poll() is not None:
                    output = process.stdout.read() if process.stdout else ""
                    self.fail(f"launch exited for {episode_id!r}: {output}")
                time.sleep(0.25)
            else:
                self.fail(f"frontier_explorer did not appear for {episode_id!r}")

            value = subprocess.check_output(
                ["ros2", "param", "get", "/frontier_explorer", "episode_boundary_episode_id"],
                text=True,
            )
            description = subprocess.check_output(
                ["ros2", "param", "describe", "/frontier_explorer", "episode_boundary_episode_id"],
                text=True,
            )
            sim_time = subprocess.check_output(
                ["ros2", "param", "get", "/frontier_explorer", "use_sim_time"],
                text=True,
            )
            autostart = subprocess.check_output(
                ["ros2", "param", "get", "/frontier_explorer", "autostart"],
                text=True,
            )
            return {
                "episode_id": value,
                "episode_description": description,
                "use_sim_time": sim_time,
                "autostart": autostart,
            }
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)

    def test_episode_ids_are_strings_and_preserved(self) -> None:
        for episode_id in self.IDS:
            with self.subTest(episode_id=episode_id):
                result = self.launch_and_read(episode_id)
                self.assertIn(f"String value is: {episode_id}", result["episode_id"])
                self.assertIn("Type: string", result["episode_description"])

    def test_other_key_parameter_types_remain_explicit(self) -> None:
        result = self.launch_and_read("true")
        self.assertIn("String value is: true", result["episode_id"])
        self.assertIn("Boolean value is: True", result["use_sim_time"])
        self.assertIn("Boolean value is: False", result["autostart"])


if __name__ == "__main__":
    unittest.main()
