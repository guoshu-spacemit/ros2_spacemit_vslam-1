"""Validate static map messages and preview settings without creating a ROS participant."""

from pathlib import Path
import runpy
import struct
import sys
from unittest.mock import Mock

from builtin_interfaces.msg import Time
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

PACKAGE = Path(__file__).resolve().parents[1]
DISPLAY = runpy.run_path(str(PACKAGE / "scripts/navigation_map_display.py"))
PREVIEW = runpy.run_path(str(PACKAGE / "launch/rtsp_preview_launch.py"))


@pytest.fixture
def registered_map(tmp_path):
    """An extra intensity channel and mixed field order must not change XYZ packing."""
    pcd = tmp_path / "map.pcd"
    pcd.write_text(
        "FIELDS intensity y x z\nSIZE 4 4 4 4\nTYPE F F F F\nWIDTH 3\nHEIGHT 1\n"
        "POINTS 3\nDATA ascii\n30 2 1 3\n40 5 4 6\n50 0 nan 1\n", encoding="utf-8",
    )
    return pcd

def test_cloud_packing_and_display_limit(registered_map):
    cloud = DISPLAY["load_map_cloud"](registered_map)
    assert cloud.header.frame_id == "map"
    assert cloud.width == 2 and cloud.height == 1
    assert cloud.is_dense and not cloud.is_bigendian
    assert cloud.point_step == 12 and cloud.row_step == 24
    assert [(field.name, field.offset) for field in cloud.fields] == [("x", 0), ("y", 4), ("z", 8)]
    assert struct.unpack("<6f", cloud.data) == (1, 2, 3, 4, 5, 6)
    assert DISPLAY["load_map_cloud"](registered_map, 1).width == 1
    with pytest.raises(ValueError, match="nonnegative"):
        DISPLAY["load_map_cloud"](registered_map, -1)

@pytest.mark.parametrize("text", [
    "x,y\n1,2\n", "x,y,z\n", "x,y,z\n1,2\n", "x,y,z\n1,2,nan\n", "x,y,x,z\n1,2,3,4\n",
])
def test_invalid_reference(tmp_path, text):
    csv_file = tmp_path / "reference.csv"
    csv_file.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError):
        DISPLAY["load_reference_path"](csv_file)

def test_static_publishers_and_marker(tmp_path, registered_map):
    csv_file = tmp_path / "map_keyframes.csv"
    csv_file.write_text("keyframe_id,y,x,z\n4,2,1,3\n", encoding="utf-8")
    reference = DISPLAY["load_reference_path"](csv_file)
    pose = reference.poses[0]
    assert pose.header.frame_id == "map"
    assert (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z) == (1, 2, 3)
    assert pose.pose.orientation.w == 1.0
    node = Mock()
    node.get_clock().now().to_msg.return_value = Time(sec=5)
    cloud = DISPLAY["load_map_cloud"](registered_map)
    DISPLAY["publish_map"](node, cloud, reference)
    publishers = {call.args[1]: call.args[2] for call in node.create_publisher.call_args_list}
    assert set(publishers) == {
        "/navigation/map_cloud", "/navigation/reference_path", "/navigation/localization_marker",
    }
    for qos in publishers.values():
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert pose.header.stamp.sec == reference.header.stamp.sec == cloud.header.stamp.sec == 5
    _, topic, handler, _ = node.create_subscription.call_args.args
    assert topic == "/navigation/localization_state"
    handler(String(data="LOCALIZED: timestamp_ns=12"))
    marker = node.create_publisher.return_value.publish.call_args.args[0]
    assert marker.text == "LOCALIZED" and marker.header.frame_id == "base_link"
    assert marker.frame_locked and marker.lifetime.sec > 0
    assert DISPLAY["localization_marker"]("UNLOCALIZED").text == "UNLOCALIZED"
    assert DISPLAY["localization_marker"]("STALE").text == "STALE"

def test_check_only_does_not_initialize_ros(monkeypatch, registered_map, capsys):
    initialize = Mock(side_effect=AssertionError("Unexpected ROS initialization"))
    monkeypatch.setattr(DISPLAY["rclpy"], "init", initialize)
    monkeypatch.setattr(sys, "argv", ["display", "--pcd-file", str(registered_map), "--check-only"])
    DISPLAY["main"]()
    assert "Map points: 2, reference poses: 0" in capsys.readouterr().out
    initialize.assert_not_called()

def test_plain_rtsp_defaults(monkeypatch):
    """Keep plain camera preview independent of LAS2 and navigation assets."""
    monkeypatch.setitem(PREVIEW["_launch_preview"].__globals__, "Node", dict)
    context = LaunchContext()
    for action in PREVIEW["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    options = PREVIEW["_launch_preview"](context)[0]
    params = evaluate_parameters(context, normalize_parameters(options["parameters"]))
    assert len(params) == 1
    assert params[0]["las2_preview_topic"] == ""
    assert not params[0]["navigation_panel"]
    assert params[0]["rtsp_url"] == "rtsp://0.0.0.0:8554/live"

def test_preview_launch(monkeypatch, tmp_path):
    """Capture the launch options without executing the MPP binary."""
    config = tmp_path / "mount.yaml"
    config.write_text("/**:\n    ros__parameters: {}\n", encoding="utf-8")
    monkeypatch.setitem(PREVIEW["_launch_preview"].__globals__, "Node", dict)
    context = LaunchContext()
    context.launch_configurations.update({
        "bridge_config": str(config),
        "las2_preview_topic": "/las2/preview/frame_desc",
        "bottom_left_canvas": "true",
        "navigation_panel": "true",
        "rtsp_url": "rtsp://127.0.0.1:8554/left",
    })
    actions = PREVIEW["generate_launch_description"]().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert isinstance(actions[-1], OpaqueFunction)
    options = actions[-1].execute(context)[0]
    profile, params = options["parameters"]
    assert profile == str(config)
    values = evaluate_parameters(context, normalize_parameters([params]))[0]
    assert values["navigation_panel"] and values["bottom_left_canvas"]
    assert values["las2_preview_topic"] == "/las2/preview/frame_desc"
    assert values["rtsp_url"] == "rtsp://127.0.0.1:8554/left"
    context.launch_configurations["bridge_config"] = str(tmp_path / "absent.yaml")
    with pytest.raises(ValueError, match="bridge_config"):
        actions[-1].execute(context)
