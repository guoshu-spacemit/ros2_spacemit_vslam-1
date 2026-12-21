#!/usr/bin/env python3
"""Publish map-frame PCD geometry, optional reference poses and RViz localization status."""

import argparse
from array import array
import csv
import math
from pathlib import Path
import sys

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Route
import numpy as np
from pct_global_planner.generate_tomogram import read_pcd
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker


def load_map_cloud(path, limit=0):
    """Pack registered map points as little-endian XYZ. A zero limit keeps every point."""
    if limit < 0:
        raise ValueError("--cloud-max-points must be nonnegative")
    points = read_pcd(path)
    if limit and len(points) > limit:
        points = points[::math.ceil(len(points) / limit)]
    xyz = np.ascontiguousarray(points, dtype="<f4")
    cloud = PointCloud2()
    cloud.header.frame_id = "map"
    cloud.height = 1
    cloud.width = len(xyz)
    cloud.fields = [
        PointField(name=name, offset=index * xyz.itemsize, datatype=PointField.FLOAT32, count=1)
        for index, name in enumerate("xyz")
    ]
    cloud.point_step = 3 * xyz.itemsize
    cloud.row_step = cloud.width * cloud.point_step
    cloud.is_dense = True
    cloud.is_bigendian = False
    cloud.data = array("B", xyz.tobytes())
    return cloud

def load_reference_path(path):
    """Build a position-only reference path from finite map-frame x, y, z CSV columns."""
    route = Route()
    route.header.frame_id = "map"
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        columns = rows.fieldnames or []
        if any(columns.count(axis) != 1 for axis in "xyz"):
            raise ValueError(f"{path} must contain unique x, y, z columns")
        for row in rows:
            try:
                xyz = tuple(float(row[axis]) for axis in "xyz")
            except (ValueError, TypeError) as error:
                raise ValueError(f"{path}:{rows.line_num} invalid coordinates") from error
            if not all(math.isfinite(value) for value in xyz):
                raise ValueError(f"{path}:{rows.line_num} nonfinite coordinates")
            pose = PoseStamped()
            pose.header = route.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
            pose.pose.orientation.w = 1.0
            route.poses.append(pose)
    if not route.poses:
        raise ValueError(f"{path} contains no reference positions")
    return route

def localization_marker(status):
    """Display the current state above the base, expiring if status updates stop."""
    state = status.partition(":")[0].strip()
    marker = Marker()
    marker.header.frame_id = "base_link"
    marker.frame_locked = True
    marker.ns = "localization_state"
    marker.type = Marker.TEXT_VIEW_FACING
    marker.pose.orientation.w = 1.0
    marker.pose.position.z = 0.8
    marker.scale.z = 0.18
    marker.lifetime.sec = 2
    marker.text = state if state in ("LOCALIZED", "UNLOCALIZED", "STALE") else "UNKNOWN"
    marker.color.a = 1.0
    marker.color.r = 0.0 if marker.text == "LOCALIZED" else 1.0
    marker.color.g = 1.0 if marker.text == "LOCALIZED" else 0.4
    return marker

def publish_map(node, cloud, route):
    """Keep static data available to late subscribers while the node is spinning."""
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    stamp = node.get_clock().now().to_msg()
    cloud.header.stamp = stamp
    node.create_publisher(PointCloud2, "/navigation/map_cloud", latched).publish(cloud)
    if route is not None:
        route.header.stamp = stamp
        node.create_publisher(Route, "/navigation/reference_path", latched).publish(route)
    marker = node.create_publisher(Marker, "/navigation/localization_marker", latched)
    node.create_subscription(String, "/navigation/localization_state",
                             lambda message: marker.publish(localization_marker(message.data)),
                             latched)

def main():
    """Load and validate all files before starting any ROS communication."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd-file", type=Path, required=True, help="ASCII or binary PCD in map")
    parser.add_argument("--reference-pose-file", type=Path, help="CSV with map x,y,z in meters")
    parser.add_argument("--cloud-max-points", type=int, default=0, help="Display limit, 0 for all")
    parser.add_argument("--check-only", action="store_true", help="Validate files without ROS")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        cloud = load_map_cloud(args.pcd_file, args.cloud_max_points)
        route = load_reference_path(args.reference_pose_file) if args.reference_pose_file else None
    except (ValueError, OSError, csv.Error) as error:
        parser.error(str(error))
    print(f"Map points: {cloud.width}, reference poses: {len(route.poses) if route else 0}")
    if args.check_only:
        return
    rclpy.init()
    node = rclpy.create_node("navigation_map_display")
    try:
        publish_map(node, cloud, route)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
