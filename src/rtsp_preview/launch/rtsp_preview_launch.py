"""Encode an MPP frame topic to RTSP with optional VIO and navigation panels."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Return the RTSP launch arguments and the preview node configured from them."""
    arguments = [
        DeclareLaunchArgument(
            "input_topic",
            default_value="/camera/left/frame_desc",
        ),
        DeclareLaunchArgument("codec", default_value="h264"),
        DeclareLaunchArgument(
            "width",
            default_value="0",
            description="Encoder width; 0 with height=0 detects the first frame.",
        ),
        DeclareLaunchArgument(
            "height",
            default_value="0",
            description="Encoder height; 0 with width=0 detects the first frame.",
        ),
        DeclareLaunchArgument("bottom_left_canvas", default_value="false"),
        DeclareLaunchArgument("cpu_load_panel", default_value="false"),
        DeclareLaunchArgument("vio_trajectory_panel", default_value="false"),
        DeclareLaunchArgument("navigation_panel", default_value="false"),
        DeclareLaunchArgument("las2_preview_topic", default_value="",
                              description="LAS2 preview descriptor topic for the canvas"),
        DeclareLaunchArgument("bridge_config", default_value="",
                              description="Optional camera mounting YAML used by navigation"),
        DeclareLaunchArgument("trajectory_touch_socket", default_value=""),
        DeclareLaunchArgument(
            "trajectory_pose_topic", default_value="/vio/pose/image"
        ),
        DeclareLaunchArgument(
            "trajectory_gravity_topic", default_value="/vio/gravity"
        ),
        DeclareLaunchArgument(
            "vio_tracking_mode_topic", default_value="/vio/tracking_mode"
        ),
        DeclareLaunchArgument("fps", default_value="30"),
        DeclareLaunchArgument("bitrate", default_value="4000000"),
        DeclareLaunchArgument("gop", default_value="30"),
        DeclareLaunchArgument("venc_channel", default_value="0"),
        DeclareLaunchArgument("mux_channel", default_value="0"),
        DeclareLaunchArgument("stream_timeout_ms", default_value="20"),
        DeclareLaunchArgument(
            "feature_topic",
            default_value="/vio/features",
        ),
        DeclareLaunchArgument("feature_overlay_enabled", default_value="false"),
        DeclareLaunchArgument("max_feature_age_ms", default_value="1000"),
        DeclareLaunchArgument("max_feature_points", default_value="450"),
        DeclareLaunchArgument("feature_radius", default_value="2"),
        DeclareLaunchArgument(
            "overlay_color_yuv",
            default_value="16731218",
        ),
        DeclareLaunchArgument("overlay_pool_depth", default_value="3"),
        DeclareLaunchArgument(
            "rtsp_url",
            default_value="rtsp://0.0.0.0:8554/live",
        ),
        DeclareLaunchArgument(
            "rtp_timestamp_source",
            default_value="arrival",
            description=(
                "RTP media clock: arrival uses the board monotonic clock; "
                "source preserves the input image timestamp."
            ),
        ),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_preview)])

def _launch_preview(context):
    """Load mounting parameters only when the operator provides a bridge profile."""
    config = LaunchConfiguration("bridge_config").perform(context)
    profiles = []
    if config:
        path = Path(config).expanduser()
        if not path.is_file():
            raise ValueError(f"bridge_config must be an existing YAML file: {config}")
        profiles.append(str(path.resolve()))
    node = Node(
        package="rtsp_preview",
        executable="rtsp_preview_node",
        name="rtsp_preview",
        output="screen",
        parameters=[*profiles, {
            "input_topic": LaunchConfiguration("input_topic"),
            "codec": LaunchConfiguration("codec"),
            "width": LaunchConfiguration("width"),
            "height": LaunchConfiguration("height"),
            "bottom_left_canvas": LaunchConfiguration("bottom_left_canvas"),
            "cpu_load_panel": LaunchConfiguration("cpu_load_panel"),
            "vio_trajectory_panel": LaunchConfiguration("vio_trajectory_panel"),
            "navigation_panel": LaunchConfiguration("navigation_panel"),
            "las2_preview_topic": ParameterValue(
                LaunchConfiguration("las2_preview_topic"), value_type=str
            ),
            "trajectory_touch_socket": ParameterValue(
                LaunchConfiguration("trajectory_touch_socket"), value_type=str
            ),
            "trajectory_pose_topic": LaunchConfiguration("trajectory_pose_topic"),
            "trajectory_gravity_topic": LaunchConfiguration("trajectory_gravity_topic"),
            "vio_tracking_mode_topic": LaunchConfiguration(
                "vio_tracking_mode_topic"
            ),
            "fps": LaunchConfiguration("fps"),
            "bitrate": LaunchConfiguration("bitrate"),
            "gop": LaunchConfiguration("gop"),
            "venc_channel": LaunchConfiguration("venc_channel"),
            "mux_channel": LaunchConfiguration("mux_channel"),
            "stream_timeout_ms": LaunchConfiguration(
                "stream_timeout_ms"
            ),
            "feature_topic": LaunchConfiguration("feature_topic"),
            "feature_overlay_enabled": LaunchConfiguration(
                "feature_overlay_enabled"
            ),
            "max_feature_age_ms": LaunchConfiguration("max_feature_age_ms"),
            "max_feature_points": LaunchConfiguration("max_feature_points"),
            "feature_radius": LaunchConfiguration("feature_radius"),
            "overlay_color_yuv": LaunchConfiguration(
                "overlay_color_yuv"
            ),
            "overlay_pool_depth": LaunchConfiguration(
                "overlay_pool_depth"
            ),
            "rtsp_url": LaunchConfiguration("rtsp_url"),
            "rtp_timestamp_source": LaunchConfiguration(
                "rtp_timestamp_source"
            ),
        }],
    )
    return [node]
