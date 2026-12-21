# Go2 planner changes:
# 2026-11-27: Retain the last successful route when a new request fails.
# 2026-11-30: Support soft costs and reachable map elevations.
# 2026-12-01: Expose distance-based obstacle penalties.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""World-frame body odometry / goals to cancellable PCT ground routes.

SPDX-License-Identifier: GPL-2.0-or-later
"""

from concurrent.futures import ThreadPoolExecutor
import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String

from .tomogram import PlanningError, TomogramPlanner


class PCTGlobalPlannerNode(Node):
    """Retain SCAN's local planner, provide native PCT reference routes."""

    def __init__(self):
        super().__init__("pct_global_planner_node")
        defaults = {
            "tomogram_file": "",
            "frame_id": "world",
            "body_pose_topic": "/go2/odom",
            "goal_topic": "/move_base_simple/goal",
            "path_topic": "/initial_path",
            "status_topic": "/pct/status",
            "visualization_path_topic": "/pct/path",
            "body_height": 0.4,
            "goal_is_body_height": False,
            "goal_use_current_height": False,
            "cost_threshold": 20.0,
            "step_cost_weight": 1.0,
            "binary_traversability": False,
            "obstacle_cost": 50.0,
            "smooth_path": False,
            "obstacle_inflation_radius_m": 0.0,
            "obstacle_inflation_cost": 20.0,
            "obstacle_inflation_decay_length_m": 0.0,
            "surface_adjacency": False,
            "max_step_height": 0.3,
            "clearance_enabled": True,
            "preferred_clearance": 0.5,
            "clearance_cost": 20.0,
            "snap_radius": 0.6,
            "snap_height_tolerance": 1.0,
            "odom_timeout": 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.options = {name: self.get_parameter(name).value for name in defaults}
        self.frame_id = self.options["frame_id"]
        self._request_id = 0
        self._goal_metadata = {}
        self._state_lock = threading.Lock()
        self._odom = None
        self._odom_received = 0.0
        self._odom_error = "No body odometry received"
        self._closing = False
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="pct-search")
        route_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(Path, self.options["path_topic"], route_qos)
        self.visual_pub = self.create_publisher(
            Path, self.options["visualization_path_topic"], route_qos
        )
        self.status_pub = self.create_publisher(String, self.options["status_topic"], route_qos)
        self.create_subscription(
            Odometry,
            self.options["body_pose_topic"],
            self.odom_callback,
            rclpy.qos.qos_profile_sensor_data,
        )
        self.create_subscription(PoseStamped, self.options["goal_topic"], self.goal_callback, 10)
        self.planner = None
        self._map_error = ""
        try:
            if not self.frame_id:
                raise PlanningError("frame_id must name the common map/odometry/goal frame")
            if not self.options["tomogram_file"]:
                raise PlanningError("tomogram_file is required for PCT planning")
            if (
                not math.isfinite(self.options["body_height"])
                or self.options["body_height"] < 0
                or not math.isfinite(self.options["odom_timeout"])
                or self.options["odom_timeout"] <= 0
            ):
                raise PlanningError(
                    "body_height must be nonnegative; odom_timeout must be positive"
                )
            self.planner = TomogramPlanner(
                self.options["tomogram_file"],
                frame_id=self.frame_id,
                **{
                    name: self.options[name]
                    for name in (
                        "cost_threshold",
                        "step_cost_weight",
                        "clearance_enabled",
                        "preferred_clearance",
                        "clearance_cost",
                        "snap_radius",
                        "snap_height_tolerance",
                        "surface_adjacency",
                        "max_step_height",
                        "binary_traversability",
                        "obstacle_cost",
                        "obstacle_inflation_radius_m",
                        "obstacle_inflation_cost",
                        "obstacle_inflation_decay_length_m",
                        "smooth_path",
                    )
                },
            )
        except Exception as error:
            self._map_error = str(error)
            self.get_logger().error(self._map_error)
        if self.planner is None:
            self.publish_status("failed", self._map_error)
        else:
            self.publish_status(
                "ready", "PCT native multilayer map loaded", map_layers=self.planner.n_layers
            )

    def publish_status(self, state, detail, **fields):
        """Publish the state, detail and extra request fields as a JSON status message."""
        message = String()
        message.data = json.dumps(
            {
                "state": state,
                "detail": detail,
                "request_id": self._request_id,
                "frame_id": self.frame_id,
                **self._goal_metadata,
                **fields,
            },
            allow_nan=False,
        )
        self.status_pub.publish(message)

    def odom_callback(self, message):
        """Cache the latest valid body pose and its local receive time for goal checks."""
        position = message.pose.pose.position
        point = np.array([position.x, position.y, position.z], dtype=np.float64)
        error = ""
        if message.header.frame_id != self.frame_id:
            error = (
                f"Body odometry frame {message.header.frame_id!r} does not match {self.frame_id}"
            )
        elif not np.all(np.isfinite(point)):
            error = "Body odometry contains nonfinite coordinates"
        with self._state_lock:
            # Localization validity only determines the start for the next goal.
            self._odom = None if error else point
            self._odom_error = error
            self._odom_received = time.monotonic()

    def goal_callback(self, message):
        # Supersede any pending search and retain the last published route until success.
        """Validate a stamped world-frame goal before queuing a route search."""
        with self._state_lock:
            self._request_id += 1
            request_id = self._request_id
            position = message.pose.position
            goal = np.array([position.x, position.y, position.z], dtype=np.float64)
            self._goal_metadata = {
                "goal_stamp_sec": int(message.header.stamp.sec),
                "goal_stamp_nanosec": int(message.header.stamp.nanosec),
                "requested_goal_frame": message.header.frame_id,
                "requested_goal": goal.tolist() if np.all(np.isfinite(goal)) else None,
            }
            error = self._map_error
            if not error and message.header.frame_id != self.frame_id:
                error = f"Goal frame {message.header.frame_id!r} does not match {self.frame_id}"
            if not error and self._odom is None:
                error = self._odom_error or "No valid body odometry received"
            if not error and time.monotonic() - self._odom_received > self.options["odom_timeout"]:
                error = "Body odometry is stale"
            if not error and not np.all(np.isfinite(goal)):
                error = "Goal contains nonfinite coordinates"
            if error:
                self.publish_status("failed", error)
                return
            start = self._odom.copy()
            start[2] -= self.options["body_height"]
            if self.options["goal_use_current_height"]:
                goal[2] = start[2]
            elif self.options["goal_is_body_height"]:
                goal[2] -= self.options["body_height"]
            self.publish_status("planning", "PCT native multilayer search")
        self._worker.submit(self.plan_request, request_id, start, goal)

    def plan_request(self, request_id, start, goal):
        """Compute a ground path and publish it only while this request remains current."""
        with self._state_lock:
            if self._closing or request_id != self._request_id:
                return
        started = time.monotonic()
        try:
            route = self.planner.plan(start, goal)
            path = Path()
            path.header.frame_id = self.frame_id
            path.header.stamp = self.get_clock().now().to_msg()
            for index, point in enumerate(route.points):
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, point)
                next_index = min(index + 1, len(route.points) - 1)
                prev_index = max(0, index - 1)
                direction = route.points[next_index] - route.points[prev_index]
                yaw = math.atan2(direction[1], direction[0])
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                path.poses.append(pose)
            with self._state_lock:
                if self._closing or request_id != self._request_id:
                    return
                self.path_pub.publish(path)
                self.visual_pub.publish(path)
                self.publish_status(
                    "success",
                    "PCT route published",
                    route_poses=len(route.points),
                    route_length=route.length,
                    layers=route.layers,
                    native_path_points=len(route.points),
                    native_path_length=route.length,
                    height_gain=route.height_gain,
                    elapsed_ms=(time.monotonic() - started) * 1000,
                    snapped_start=route.snapped_start.tolist(),
                    snapped_goal=route.snapped_goal.tolist(),
                )
        except Exception as error:
            with self._state_lock:
                if self._closing or request_id != self._request_id:
                    return
                self.publish_status("failed", str(error))
                self.get_logger().warning(f"PCT route rejected: {error}")

    def destroy_node(self):
        """Stop accepting new goals and close the search worker before ROS shutdown."""
        with self._state_lock:
            self._closing = True
            self._request_id += 1
        self._worker.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    """Spin the PCT planner with optional ROS arguments until shutdown."""
    rclpy.init(args=args)
    node = PCTGlobalPlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
