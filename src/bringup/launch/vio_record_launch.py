"""Camera + LAS2 + VIO + original MJPEG recording in one fresh session."""
import json
import hashlib
from pathlib import Path
import runpy
import shutil

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    """Create the recording directory and return the recorder and VIO actions.

    The launch context supplies the recording, camera and calibration options.
    Setup writes camera, calibration and replay snapshots before launch.
    """
    session = Path(LaunchConfiguration("session_directory").perform(context)).resolve()
    camera_path = Path(LaunchConfiguration("camera_config_file").perform(context))
    camera = json.loads(camera_path.read_text())
    layout = runpy.run_path(str(Path(__file__).parents[1] / "scripts/stereo_layout.py"))
    layout["apply_left_eye_side"](camera, LaunchConfiguration("left_eye_side").perform(context))
    compressed = camera.get("streams", {}).get("compressed", {})
    if not compressed.get("enabled", False):
        raise RuntimeError("Camera config must enable streams.compressed")
    if camera.get("timestamp", {}).get("source") not in (
            "embedded_exposure_start", "embedded_exposure_midpoint"):
        raise RuntimeError("Stereo VIO recording requires embedded exposure timestamps")
    camera_fps = int(LaunchConfiguration("camera_fps", default="0").perform(context))
    if camera_fps < 0:
        raise RuntimeError("camera_fps must be zero (JSON) or positive")
    if camera_fps:
        camera["camera"]["fps"] = camera_fps
    session.mkdir(parents=True, exist_ok=False)
    camera_snapshot = session / "camera.json"
    calibration_snapshot = session / "calibration.yaml"
    calibration = Path(LaunchConfiguration("calibration_file").perform(context))
    imu_calibration = LaunchConfiguration("imu_calibration_file", default="").perform(context)
    imu_calibration_snapshot = calibration_snapshot
    snapshot_files = ("camera.json", "calibration.yaml", "vio_parameters.yaml")
    if imu_calibration:
        imu_calibration_snapshot = session / "imu.yaml"
        shutil.copyfile(imu_calibration, imu_calibration_snapshot)
        snapshot_files += ("imu.yaml",)
    shutil.copyfile(calibration, calibration_snapshot)
    camera.setdefault("calibration", {})["file"] = calibration_snapshot.name
    camera_snapshot.write_text(json.dumps(camera, indent=2) + "\n")
    imu = camera.get("imu", {})
    imu_enabled = imu.get("enabled", False)
    if type(imu_enabled) is not bool:
        raise RuntimeError("imu.enabled must be boolean")
    imu_topic = imu.get("raw", {}).get("ros_topic", "")
    if imu_enabled and (not isinstance(imu_topic, str) or not imu_topic.strip()):
        raise RuntimeError("IMU recording requires imu.raw.ros_topic")
    config = {
        "output_dir": str(session.parent),
        "cameras": [{"name": "camera0", "topic": compressed["topic"], "codec": "mjpeg"}],
        # IMU callbacks can extend beyond the video recording boundary.
        # Preserve those real samples independently of embedded video metadata.
        "imus": [{"name": "camera0", "topic": imu_topic, "enabled": True,
                  "queue_depth": 2048}] if imu_enabled else [],
    }
    config_path = session / "recorder.json"
    config_path.write_text(json.dumps(config, indent=2) + "\n")
    enable_vio = LaunchConfiguration("enable_vio").perform(context) == "true"
    enabled = enable_vio and LaunchConfiguration("record_vio").perform(context) == "true"
    bool_keys = ("use_imu", "enable_external_propagation",
                 "asynchronous_processing", "slam_enabled",
                 "enable_stationary_initialization", "rotation_bridge_enabled",
                 "separate_stereo_ingress", "publish_features")
    defaults = {"use_imu": "true", "enable_external_propagation": "false",
                "asynchronous_processing": "true", "slam_enabled": "false",
                "enable_stationary_initialization": "false",
                "rotation_bridge_enabled": "true", "separate_stereo_ingress": "true",
                "propagation_max_age_ms": "200.0",
                "publish_features": "true", "trajectory_max_length": "2000",
                "trajectory_publish_period_ms": "100", "visualization_publish_period_ms": "50",
                "imu_frequency_hz": "0.0", "minimum_observation_depth_m": "0.0",
                "image_width": "640", "image_height": "400",
                "image_queue_depth": "1", "sync_queue_depth": "2"}
    parameters = {}
    float_keys = ("imu_frequency_hz", "minimum_observation_depth_m", "propagation_max_age_ms")
    for key, default in defaults.items():
        value = LaunchConfiguration(key, default=default).perform(context)
        if key in bool_keys:
            parameters[key] = value.lower() == "true"
        elif key in float_keys:
            parameters[key] = float(value)
        else:
            parameters[key] = int(value)
    screen_enabled = LaunchConfiguration("enable_screen").perform(context).lower() == "true"
    panel_enabled = LaunchConfiguration("feature_panel_enabled").perform(context).lower() == "true"
    parameters["publish_frame_diagnostics"] = screen_enabled and panel_enabled
    (session / "vio_parameters.yaml").write_text(yaml.safe_dump(parameters))
    (session / "replay_contract.json").write_text(json.dumps({
        "version": 2, "replay_mode": "images_and_imu",
        "input_sha256": {name: hashlib.sha256((session / name).read_bytes()).hexdigest()
                         for name in snapshot_files},
    }, indent=2) + "\n")
    bringup = get_package_share_directory("bringup")
    return [
        RegisterEventHandler(OnProcessExit(on_exit=[
            EmitEvent(event=Shutdown(reason="Recording pipeline child exited"))])),
        Node(
            package="camera_io",
            executable="recorder_node",
            name="recorder",
            output="screen",
            parameters=[{
                "config_file": str(config_path),
                "session_directory": str(session),
                "camera_write_queue_depth": LaunchConfiguration("camera_write_queue_depth"),
                "camera_write_buffer_bytes": LaunchConfiguration("camera_write_buffer_bytes"),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(bringup) / "launch/vio_las2_mapping_launch.py")),
            launch_arguments={
                "camera_config_file": str(camera_snapshot),
                "left_eye_side": "config",
                "calibration_file": str(calibration_snapshot),
                "imu_calibration_file": str(imu_calibration_snapshot),
                "model_path": LaunchConfiguration("model_path"),
                "vio_frame_record_file": str(session / "vio_frames.csv") if enabled else "",
                "enable_mapping": LaunchConfiguration("enable_screen"),
                "enable_gles_drm": LaunchConfiguration("enable_screen"),
                "feature_panel_enabled": LaunchConfiguration("feature_panel_enabled"),
                "publish_frame_diagnostics": str(parameters["publish_frame_diagnostics"]).lower(),
                "enable_rtsp": "false", "enable_esdf_rtsp": "false",
                "publish_las2_preview": LaunchConfiguration("enable_screen"),
                "record_enabled": "false",
                "enable_las2": LaunchConfiguration("enable_las2"),
                "enable_vio": LaunchConfiguration("enable_vio"),
                # Standalone capture has no image pose to release LAS2's input queue.
                **({} if enable_vio else {"las2_pose_gate_topic": ""}),
                "rotation_bridge_enabled": LaunchConfiguration("rotation_bridge_enabled"),
                "separate_stereo_ingress": LaunchConfiguration("separate_stereo_ingress"),
                "propagation_max_age_ms": LaunchConfiguration("propagation_max_age_ms"),
            }.items()),
    ]


def generate_launch_description():
    """Declare recording inputs and snapshot the effective camera and VIO settings."""
    return LaunchDescription([
        DeclareLaunchArgument(
            "session_directory", description="New, non-existing session directory"
        ),
        DeclareLaunchArgument("camera_config_file", default_value=str(
            Path(get_package_share_directory("camera_io")) / "config/usb_stereo_4000x1200.json")),
        DeclareLaunchArgument("camera_fps", default_value="0"),
        DeclareLaunchArgument("left_eye_side", default_value="config",
                              choices=["config", "left", "right"]),
        DeclareLaunchArgument("minimum_observation_depth_m", default_value="0.0"),
        DeclareLaunchArgument("rotation_bridge_enabled", default_value="true",
                              choices=["true", "false"]),
        DeclareLaunchArgument("separate_stereo_ingress", default_value="true",
                              choices=["true", "false"]),
        DeclareLaunchArgument("propagation_max_age_ms", default_value="200.0"),
        DeclareLaunchArgument("enable_stationary_initialization", default_value="false",
                              choices=["true", "false"]),
        DeclareLaunchArgument("calibration_file", default_value=str(
            Path(get_package_share_directory("camera_io")) / "config/0.yaml")),
        DeclareLaunchArgument("imu_calibration_file", default_value="",
                              description="Separate IMU calibration; empty uses calibration_file"),
        DeclareLaunchArgument("model_path"),
        DeclareLaunchArgument("camera_write_queue_depth", default_value="32"),
        DeclareLaunchArgument("camera_write_buffer_bytes", default_value="2097152"),
        DeclareLaunchArgument("enable_screen", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("feature_panel_enabled", default_value="true",
                              choices=["true", "false"]),
        DeclareLaunchArgument("record_vio", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_las2", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_vio", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
