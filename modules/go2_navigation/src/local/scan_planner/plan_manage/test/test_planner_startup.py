# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# 2026-12-20: Standardized SDK Python formatting.
# Added checks for planner initialization and clean shutdown.
"""Smoke-test that the migrated planner accepts its ROS 2 parameter file."""

import os
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    """Launch the planner and register the actions used by the startup test."""
    config = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "planner.yaml")
    )
    planner = launch_ros.actions.Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        parameters=[config],
        output="screen",
    )
    return (
        launch.LaunchDescription([planner, launch_testing.actions.ReadyToTest()]),
        {"planner": planner},
    )


class TestPlannerStartup(unittest.TestCase):
    def test_process_starts(self, proc_info, proc_output, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=15)
        proc_output.assertWaitFor(
            "[FSM]: state: INIT", process=planner, stream="stdout", timeout=15
        )


@launch_testing.post_shutdown_test()
class TestPlannerExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, planner):
        launch_testing.asserts.assertExitCodes(proc_info, process=planner)
