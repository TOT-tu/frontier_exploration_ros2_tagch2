from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from typing import Any

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _create_frontier_actions(context):
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")
    autostart_value = LaunchConfiguration("autostart").perform(context)
    control_service_enabled_value = LaunchConfiguration("control_service_enabled").perform(context)
    map_qos_durability = LaunchConfiguration("map_qos_durability")
    map_qos_autodetect_on_startup = LaunchConfiguration("map_qos_autodetect_on_startup")
    map_qos_autodetect_timeout_s = LaunchConfiguration("map_qos_autodetect_timeout_s")
    costmap_qos_reliability = LaunchConfiguration("costmap_qos_reliability")
    episode_boundary_observation_enabled = LaunchConfiguration("episode_boundary_observation_enabled")
    episode_boundary_episode_id = ParameterValue(
        LaunchConfiguration("episode_boundary_episode_id"),
        value_type=str,
    )
    episode_boundary_event_topic = LaunchConfiguration("episode_boundary_event_topic")
    def as_bool(value: str) -> bool:
        lowered = value.strip().lower()
        if lowered in ("true", "1", "yes", "on"):
            return True
        if lowered in ("false", "0", "no", "off"):
            return False
        raise ValueError(f"invalid boolean launch value: {value!r}")

    frontier_overrides: dict[str, Any] = {
        "ours_endgame_policy_mode": ParameterValue(LaunchConfiguration("ours_endgame_policy_mode"), value_type=str),
        "ours_endgame_evidence_directory": ParameterValue(LaunchConfiguration("ours_endgame_evidence_directory"), value_type=str),
        "use_sim_time": as_bool(use_sim_time.perform(context)),
        "map_qos_durability": map_qos_durability,
        "map_qos_autodetect_on_startup": map_qos_autodetect_on_startup,
        "map_qos_autodetect_timeout_s": map_qos_autodetect_timeout_s,
        "costmap_qos_reliability": costmap_qos_reliability,
        "early_zero_recheck": as_bool(LaunchConfiguration("early_zero_recheck").perform(context)),
        "episode_boundary_observation_enabled": as_bool(episode_boundary_observation_enabled.perform(context)),
        "episode_boundary_episode_id": episode_boundary_episode_id,
        "episode_boundary_event_topic": episode_boundary_event_topic,
    }
    if autostart_value != "":
        frontier_overrides["autostart"] = as_bool(autostart_value)
    if control_service_enabled_value != "":
        frontier_overrides["control_service_enabled"] = as_bool(control_service_enabled_value)

    frontier_node = Node(
        package="frontier_exploration_ros2",
        executable="frontier_explorer",
        name="frontier_explorer",
        namespace=namespace,
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            params_file,
            frontier_overrides,
        ],
    )

    return [frontier_node]


def generate_launch_description():
    pkg_share = get_package_share_directory("frontier_exploration_ros2")
    default_params = (Path(pkg_share) / "config" / "params.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("ours_endgame_policy_mode", default_value="off"),
            DeclareLaunchArgument("ours_endgame_evidence_directory", default_value=""),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Optional namespace for the frontier explorer node.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params),
                description="Parameter file for frontier_explorer.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation time.",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="Log level (debug, info, warn, error, fatal).",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="",
                description="Optional override for explorer autostart. Leave empty to use the parameter file.",
            ),
            DeclareLaunchArgument(
                "control_service_enabled",
                default_value="",
                description=(
                    "Optional override for frontier control service availability. "
                    "Leave empty to use the parameter file."
                ),
            ),
            DeclareLaunchArgument(
                "map_qos_durability",
                default_value="transient_local",
                description="Map durability: transient_local | volatile | system_default.",
            ),
            DeclareLaunchArgument(
                "map_qos_autodetect_on_startup",
                default_value="false",
                description="Enable startup-only map durability autodetect.",
            ),
            DeclareLaunchArgument(
                "map_qos_autodetect_timeout_s",
                default_value="2.0",
                description="Autodetect timeout per attempt in seconds.",
            ),
            DeclareLaunchArgument(
                "costmap_qos_reliability",
                default_value="reliable",
                description="Costmap reliability: reliable | best_effort | system_default.",
            ),
            DeclareLaunchArgument("early_zero_recheck", default_value="false"),
            DeclareLaunchArgument(
                "episode_boundary_observation_enabled",
                default_value="false",
                description="Enable read-only structured Episode boundary events.",
            ),
            DeclareLaunchArgument(
                "episode_boundary_episode_id",
                default_value="",
                description="Episode identity for structured boundary events.",
            ),
            DeclareLaunchArgument(
                "episode_boundary_event_topic",
                default_value="/explore/episode_boundary_event",
                description="Structured Episode boundary event topic.",
            ),
            OpaqueFunction(function=_create_frontier_actions),
        ]
    )
