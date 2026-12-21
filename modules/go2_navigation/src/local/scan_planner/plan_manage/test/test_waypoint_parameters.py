# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# 2026-12-20: Standardized SDK Python formatting.
# Updated the waypoint file path and startup checks.
"""Verify that the flat ROS 2 waypoint array is accepted at startup."""

import os
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    """Launch the planner and register the actions used by the startup test."""
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    planner = launch_ros.actions.Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        parameters=[
            os.path.join(root, "config", "planner.yaml"),
            os.path.join(root, "config", "keypoints_example.yaml"),
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription([planner, launch_testing.actions.ReadyToTest()]),
        {"planner": planner},
    )


class TestWaypointParameters(unittest.TestCase):
    def test_process_starts(self, proc_info, proc_output, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=15)
        proc_output.assertWaitFor("Preset waypoint mode will start", process=planner, timeout=15)
