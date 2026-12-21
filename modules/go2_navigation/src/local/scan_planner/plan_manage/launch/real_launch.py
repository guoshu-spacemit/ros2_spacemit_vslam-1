# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# Adapted launch settings from run.launch.py. Added shared map visualization on 2026-12-09.
# 2026-12-20: Standardized SDK Python formatting.
# 2026-12-21: Inherit the ROS domain for native DDS by default.
"""Launch SCAN-Planner and its velocity tracker for a real robot."""

import os
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value):
    return value.lower() in ("1", "true", "yes", "on")


def _setup(context):
    scan_share = get_package_share_directory("scan_planner")
    planner_yaml = os.path.join(scan_share, "config", "planner.yaml")
    controllers_yaml = os.path.join(scan_share, "config", "controllers.yaml")

    navi_mode = int(LaunchConfiguration("navi_mode").perform(context))
    global_planner = LaunchConfiguration("global_planner").perform(context)
    tomogram_file = LaunchConfiguration("tomogram_file").perform(context)
    if global_planner not in ("none", "pct", "external"):
        raise RuntimeError("global_planner must be 'none', 'pct', or 'external'")
    if global_planner in ("pct", "external"):
        navi_mode = 3
    allow_local_fallback = _as_bool(LaunchConfiguration("allow_local_fallback").perform(context))
    global_path_is_body_height = _as_bool(
        LaunchConfiguration("global_path_is_body_height").perform(context)
    )
    if allow_local_fallback and global_planner != "external":
        raise RuntimeError("allow_local_fallback requires global_planner=external arbitration")
    if global_path_is_body_height and global_planner != "external":
        raise RuntimeError("global_path_is_body_height requires global_planner=external")
    if global_planner == "pct":
        if not os.path.isfile(tomogram_file):
            raise RuntimeError("global_planner=pct requires an existing tomogram_file")
    sensor_type = LaunchConfiguration("sensor_type").perform(context)
    keypoints_file = LaunchConfiguration("keypoints_file").perform(context)
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    dds_shared_memory_only = _as_bool(
        LaunchConfiguration("dds_shared_memory_only").perform(context)
    )
    controller_native_dds = _as_bool(LaunchConfiguration("controller_native_dds").perform(context))
    use_navigation_shm = _as_bool(LaunchConfiguration("use_navigation_shm").perform(context))
    map_visualization_shm = _as_bool(LaunchConfiguration("map_visualization_shm").perform(context))
    visualization_shm_name = f"/scan_map_viz_{uuid.uuid4().hex}" if map_visualization_shm else ""
    need_extrinsic = _as_bool(LaunchConfiguration("need_extrinsic").perform(context))

    if navi_mode not in (1, 2, 3):
        raise RuntimeError("navi_mode must be 1, 2, or 3")
    if sensor_type not in ("lidar", "depth"):
        raise RuntimeError("sensor_type must be 'lidar' or 'depth'")
    if navi_mode == 2 and (not keypoints_file or not os.path.isfile(keypoints_file)):
        raise RuntimeError(
            "navi_mode=2 requires keypoints_file to reference a ROS 2 parameter YAML"
        )

    common = {"use_sim_time": use_sim_time}
    planner_overrides = {
        **common,
        "fsm.navi_mode": navi_mode,
        "fsm.use_global_path": global_planner != "none",
        "fsm.global_path_is_body_height": global_path_is_body_height,
        "fsm.allow_local_fallback": allow_local_fallback,
        "fsm.reference_frame": LaunchConfiguration("reference_frame"),
        "fsm.reference_alignment_topic": LaunchConfiguration("reference_alignment_topic"),
        "fsm.reject_negative_goal_z": _as_bool(
            LaunchConfiguration("reject_negative_goal_z").perform(context)
        ),
        **{
            "fsm." + name: float(LaunchConfiguration(name).perform(context))
            for name in (
                "global_lookahead_distance",
                "global_height_window",
                "global_height_slope_change",
                "global_height_change_threshold",
            )
        },
        "grid_map.body_height": LaunchConfiguration("body_height"),
        "grid_map.frame_id": LaunchConfiguration("frame_id"),
        "grid_map.sensor_type": sensor_type,
        "grid_map.cloud_is_world": False,
        "grid_map.need_extrinsic": need_extrinsic,
        # Configured mounting transform for the sensor pose input.
        # /LIO/odom_imu carries the synchronized base pose; GridMap applies this
        # extrinsic before transforming lidar-frame points into world.
        "grid_map.lidar_extrinsic.x": 0.31,
        "grid_map.lidar_extrinsic.y": 0.03,
        "grid_map.lidar_extrinsic.z": 0.12,
        "grid_map.lidar_extrinsic.roll": 0.0,
        "grid_map.lidar_extrinsic.pitch": 0.0,
        "grid_map.lidar_extrinsic.yaw": 0.0,
        "grid_map.dds_cloud_topic": LaunchConfiguration("cloud_topic"),
        "grid_map.dds_body_pose_topic": LaunchConfiguration("body_pose_topic"),
        "grid_map.dds_domain_id": LaunchConfiguration("dds_domain_id"),
        "grid_map.dds_shared_memory_only": dds_shared_memory_only,
        "grid_map.use_navigation_shm": use_navigation_shm,
        "grid_map.navigation_shm_name": LaunchConfiguration("navigation_shm_name"),
        "grid_map.visualization_shm_name": visualization_shm_name,
        "dds.body_pose_topic": LaunchConfiguration("body_pose_topic"),
        "dds.domain_id": LaunchConfiguration("dds_domain_id"),
    }
    if sensor_type == "depth":
        planner_overrides.update(
            {
                "grid_map.cx": 317.19183349609375,
                "grid_map.cy": 256.4806823730469,
                "grid_map.fx": 609.5884399414062,
                "grid_map.fy": 609.22021484375,
            }
        )

    planner_parameters = [planner_yaml]
    if keypoints_file:
        planner_parameters.append(keypoints_file)
    planner_parameters.append(planner_overrides)
    controller_parameters = {
        **common,
        "input.localization_status_topic": ParameterValue(
            LaunchConfiguration("controller_localization_status_topic"), value_type=str
        ),
        "input.use_native_dds": controller_native_dds,
        "input.use_navigation_shm": use_navigation_shm,
        "input.navigation_shm_name": LaunchConfiguration("navigation_shm_name"),
        "input.dds_domain_id": LaunchConfiguration("dds_domain_id"),
        "input.dds_body_pose_topic": LaunchConfiguration("body_pose_topic"),
        "input.dds_shared_memory_only": dds_shared_memory_only,
    }

    actions = [
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            parameters=planner_parameters,
            remappings=[
                ("body_pose", LaunchConfiguration("body_pose_topic")),
                ("sensor_pose", LaunchConfiguration("sensor_pose_topic")),
                ("cloud", LaunchConfiguration("cloud_topic")),
                ("depth", LaunchConfiguration("depth_topic")),
                ("move_base_simple/goal", LaunchConfiguration("goal_topic")),
                ("initial_path", LaunchConfiguration("initial_path_topic")),
            ],
        ),
        Node(
            package="scan_planner",
            executable="closed_loop_controller",
            name="closed_loop_controller",
            output="screen",
            parameters=[controllers_yaml, controller_parameters],
            remappings=[
                ("planning/bspline", "/planning/bspline"),
                ("body_pose", LaunchConfiguration("body_pose_topic")),
                ("cmd_vel", LaunchConfiguration("cmd_vel_topic")),
            ],
        ),
    ]

    if map_visualization_shm:
        visualizer_cpus = LaunchConfiguration("map_visualization_cpus").perform(context)
        actions.append(
            Node(
                package="plan_env",
                executable="scan_map_visualizer",
                name="scan_map_visualizer",
                output="screen",
                prefix=f"taskset -c {visualizer_cpus}" if visualizer_cpus else None,
                parameters=[
                    {
                        **common,
                        "grid_map.frame_id": LaunchConfiguration("frame_id"),
                        "grid_map.visualization_shm_name": visualization_shm_name,
                    }
                ],
            )
        )

    if global_planner == "pct":
        actions.append(
            Node(
                package="pct_global_planner",
                executable="pct_global_planner_node",
                name="pct_global_planner",
                output="screen",
                parameters=[
                    LaunchConfiguration("pct_config_file"),
                    {
                        **common,
                        "tomogram_file": tomogram_file,
                        "frame_id": LaunchConfiguration("frame_id"),
                        "body_height": LaunchConfiguration("body_height"),
                        "body_pose_topic": "/planning/body_odom",
                        "goal_topic": LaunchConfiguration("goal_topic"),
                        "path_topic": LaunchConfiguration("initial_path_topic"),
                    },
                ],
            )
        )
    return actions


def generate_launch_description():
    """Return the launch configuration for the SCAN planner and controller."""
    return LaunchDescription(
        [
            DeclareLaunchArgument("navi_mode", default_value="1"),
            DeclareLaunchArgument(
                "global_planner",
                default_value="none",
                description=(
                    "none: local navigation; pct: built-in PCT; external: application routes"
                ),
            ),
            DeclareLaunchArgument("tomogram_file", default_value=""),
            DeclareLaunchArgument("allow_local_fallback", default_value="false"),
            DeclareLaunchArgument(
                "global_path_is_body_height",
                default_value="false",
                description="External body XYZ path: preserve Z and use the full arc lookahead",
            ),
            DeclareLaunchArgument(
                "reference_frame",
                default_value="",
                description="Global reference frame; empty uses the local planning frame",
            ),
            DeclareLaunchArgument(
                "reference_alignment_topic", default_value="/navigation/map_to_odom"
            ),
            DeclareLaunchArgument("global_lookahead_distance", default_value="5.0"),
            DeclareLaunchArgument("global_height_window", default_value="0.5"),
            DeclareLaunchArgument("global_height_slope_change", default_value="0.20"),
            DeclareLaunchArgument("global_height_change_threshold", default_value="0.12"),
            DeclareLaunchArgument(
                "pct_config_file",
                default_value=os.path.join(
                    get_package_share_directory("scan_planner"), "config", "pct.yaml"
                ),
            ),
            DeclareLaunchArgument("body_height", default_value="0.4"),
            DeclareLaunchArgument("sensor_type", default_value="lidar"),
            DeclareLaunchArgument("keypoints_file", default_value=""),
            DeclareLaunchArgument("body_pose_topic", default_value="/LIO/odom_vehicle"),
            DeclareLaunchArgument("sensor_pose_topic", default_value="/LIO/odom_imu"),
            DeclareLaunchArgument("cloud_topic", default_value="/LIO/clouds_lidar"),
            DeclareLaunchArgument(
                "depth_topic", default_value="/camera/aligned_depth_to_color/image_raw"
            ),
            DeclareLaunchArgument("goal_topic", default_value="/move_base_simple/goal"),
            DeclareLaunchArgument(
                "reject_negative_goal_z",
                default_value="true",
                description=(
                    "Preserve the legacy negative-Z goal filter; "
                    "false accepts transformed odom goals"
                ),
            ),
            DeclareLaunchArgument("initial_path_topic", default_value="/initial_path"),
            DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument(
                "controller_localization_status_topic",
                default_value="",
                description="Gate motion on live LOCALIZED status when a topic is provided",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "dds_domain_id", default_value=EnvironmentVariable("ROS_DOMAIN_ID", default_value="0")
            ),
            DeclareLaunchArgument("dds_shared_memory_only", default_value="false"),
            DeclareLaunchArgument("controller_native_dds", default_value="false"),
            DeclareLaunchArgument("use_navigation_shm", default_value="false"),
            DeclareLaunchArgument("navigation_shm_name", default_value="/uav_navigation_input_v1"),
            DeclareLaunchArgument(
                "map_visualization_shm",
                default_value="true",
                description="Publish occupancy clouds from a separate SHM reader process",
            ),
            DeclareLaunchArgument(
                "map_visualization_cpus",
                default_value="",
                description="Optional taskset CPU list for the map visualizer",
            ),
            DeclareLaunchArgument("need_extrinsic", default_value="true"),
            DeclareLaunchArgument("frame_id", default_value="world"),
            OpaqueFunction(function=_setup),
        ]
    )
