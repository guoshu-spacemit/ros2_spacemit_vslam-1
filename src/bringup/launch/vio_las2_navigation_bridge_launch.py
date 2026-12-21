"""Run stereo sensing with the local navigation bridge."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the local bridge without requiring a planner or saved-map models."""
    topics = {
        "image_pose_topic": "/vio/pose/image",
        "gravity_topic": "/vio/gravity",
        "depth_topic": "/las2/depth_desc",
    }
    bridge_arguments = {
        **topics,
        "bridge_config": "",
        "world_frame": "world",
        "shm_name": "/uav_navigation_input_v1",
    }
    sensing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(__file__).with_name("vio_las2_mapping_launch.py"))),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in topics},
            "enable_mapping": "false",
            "desktop_viewer_enabled": "false",
            "enable_rtsp": "false",
            "enable_esdf_rtsp": "false",
            "publish_las2_preview": "false",
        }.items(),
    )
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("navigation_bridge"), "launch", "navigation_bridge_launch.py",
        ])),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in bridge_arguments},
            "sensor_tf_from_base": "true",
        }.items(),
    )
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value)
          for name, value in bridge_arguments.items()),
        DeclareLaunchArgument("model_path", description="LAS2 stereo depth model"),
        GroupAction([bridge]),
        GroupAction([sensing]),
    ])
