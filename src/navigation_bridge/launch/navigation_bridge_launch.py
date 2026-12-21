"""Join stereo VIO and LAS2 depth for the local SCAN-Planner."""

import json
import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


IDENTITY = [float(index % 5 == 0) for index in range(16)]


def load_map_from_native_map(path):
    """Row-major planning-map-from-visual-map transform; identity without a file."""
    if not path:
        return list(IDENTITY)
    matrix = json.loads(Path(path).read_text(encoding="utf-8"))["map_from_visual_map"]
    values = [float(value) for row in matrix for value in row]
    if len(values) != 16 or not all(math.isfinite(value) for value in values):
        raise ValueError("map_from_visual_map must hold a finite 4x4 matrix")
    return values


def _launch_node(context):
    """Validate the selected bridge configuration and build the ROS node actions."""
    def value(name):
        """Resolve a launch argument as text in this launch context."""
        return LaunchConfiguration(name).perform(context)

    config = value("bridge_config")
    if config and not Path(config).is_file():
        raise ValueError(f"bridge_config must be an existing file: {config}")
    parameters = {
        "image_pose_topic": LaunchConfiguration("image_pose_topic"),
        "depth_topic": LaunchConfiguration("depth_topic"),
        "gravity_topic": LaunchConfiguration("gravity_topic"),
        "world_frame": LaunchConfiguration("world_frame"),
        "vio_world_frame": LaunchConfiguration("vio_world_frame"),
        "shm_name": LaunchConfiguration("shm_name"),
        "publish_tf": ParameterValue(LaunchConfiguration("publish_tf"), value_type=bool),
        "sensor_tf_from_base": ParameterValue(
            LaunchConfiguration("sensor_tf_from_base"), value_type=bool
        ),
        "ready_topic": ParameterValue(LaunchConfiguration("ready_topic"), value_type=str),
    }
    if value("enable_map_alignment") == "true":
        # An independent relocalizer supplies verified physical-left poses. The
        # bridge owns map -> odom, the navigation state and VIO jump detection.
        parameters.update({
            "enable_map_alignment": True,
            "map_alignment_source": "external",
            "map_frame": value("map_frame"),
            "native_map_frame": value("native_map_frame"),
            "left_camera_frame": value("left_camera_frame"),
            "vio_rig_frame": value("vio_rig_frame"),
            "global_map_pose_topic": value("global_map_pose_topic"),
            "local_tracking_mode_topic": value("tracking_mode_topic"),
            "map_from_native_map_row_major16": load_map_from_native_map(
                value("map_from_visual_map_file")),
            "keep_pose_during_relocalization": value("retain_map_alignment") == "true",
            "map_alignment_history_capacity": int(value("map_alignment_history_capacity")),
            "map_alignment_maximum_pair_age_ms": int(value("map_alignment_maximum_pair_age_ms")),
            "map_alignment_maximum_age_ms": int(value("map_alignment_maximum_age_ms")),
            "map_alignment_jump_translation_m": float(value("map_alignment_jump_translation_m")),
            "map_alignment_jump_rotation_deg": float(value("map_alignment_jump_rotation_deg")),
            "map_to_odom_topic": value("map_to_odom_topic"),
            "localization_state_topic": value("localization_state_topic"),
            "map_odom_topic": value("map_odom_topic"),
        })
    return [
        Node(
            package="navigation_bridge",
            executable="navigation_bridge_node",
            name="navigation_bridge",
            output="screen",
            parameters=[config, parameters] if config else [parameters],
        )
    ]


def generate_launch_description():
    """Declare bridge options and defer file validation until launch substitutions resolve."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bridge_config",
                default_value="",
                description="Optional ROS parameter YAML with measured camera mounting extrinsics",
            ),
            DeclareLaunchArgument("image_pose_topic", default_value="/vio/pose/image"),
            DeclareLaunchArgument("depth_topic", default_value="/las2/depth_desc"),
            DeclareLaunchArgument("gravity_topic", default_value="/vio/gravity"),
            DeclareLaunchArgument("world_frame", default_value="world"),
            DeclareLaunchArgument("vio_world_frame", default_value="vio_world"),
            DeclareLaunchArgument("shm_name", default_value="/uav_navigation_input_v1"),
            DeclareLaunchArgument("publish_tf", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "sensor_tf_from_base", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument("ready_topic", default_value=""),
            DeclareLaunchArgument(
                "enable_map_alignment", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument("map_frame", default_value="map"),
            DeclareLaunchArgument(
                "native_map_frame",
                default_value="visual_map",
                description="Frame of the relocalizer's verified poses",
            ),
            DeclareLaunchArgument("left_camera_frame", default_value="left_camera"),
            DeclareLaunchArgument("vio_rig_frame", default_value="camera_rig"),
            DeclareLaunchArgument("global_map_pose_topic", default_value="/localization/map_pose"),
            DeclareLaunchArgument("tracking_mode_topic", default_value="/vio/tracking_mode"),
            DeclareLaunchArgument(
                "map_from_visual_map_file",
                default_value="",
                description="JSON with map_from_visual_map; empty when both maps share one frame",
            ),
            DeclareLaunchArgument(
                "retain_map_alignment", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument("map_alignment_history_capacity", default_value="512"),
            DeclareLaunchArgument("map_alignment_maximum_pair_age_ms", default_value="4000"),
            DeclareLaunchArgument("map_alignment_maximum_age_ms", default_value="8000"),
            DeclareLaunchArgument("map_alignment_jump_translation_m", default_value="0.5"),
            DeclareLaunchArgument("map_alignment_jump_rotation_deg", default_value="10.0"),
            DeclareLaunchArgument("map_to_odom_topic", default_value="/navigation/map_to_odom"),
            DeclareLaunchArgument(
                "localization_state_topic", default_value="/navigation/localization_state"
            ),
            DeclareLaunchArgument("map_odom_topic", default_value="/navigation/map_odom"),
            OpaqueFunction(function=_launch_node),
        ]
    )
