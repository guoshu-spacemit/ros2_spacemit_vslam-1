"""Check packed eye selection and recording snapshots without starting ROS nodes."""

import json
from pathlib import Path
import runpy
import sys

import pytest

BRINGUP = Path(__file__).resolve().parents[1]
CAMERA_CONFIG = BRINGUP.parent / "camera_io/config/usb_stereo_4000x1200.json"
sys.path.insert(0, str(BRINGUP / "scripts"))

import stereo_layout  # noqa: E402

def _camera(side):
    camera = json.loads(CAMERA_CONFIG.read_text(encoding="utf-8"))
    camera["streams"]["left"]["crop"]["x"] = 160 if side == "left" else 2080
    camera["streams"]["right"]["crop"]["x"] = 2080 if side == "left" else 160
    return camera

@pytest.mark.parametrize("initial", ["left", "right"])
@pytest.mark.parametrize("requested", ["config", "left", "right"])
def test_snapshot_changes_only_crop_offsets(initial, requested):
    camera = _camera(initial)
    expected = initial if requested == "config" else requested
    layout = stereo_layout.resolve_layout(camera, requested)
    assert stereo_layout.get_left_eye_side(layout) == expected
    assert camera == _camera(initial)
    # Reapplying an override must preserve the physical topics, calibration and IMU.
    for _ in range(2):
        stereo_layout.apply_left_eye_side(camera, requested)
        assert camera == _camera(expected)
        assert stereo_layout.resolve_layout(camera) == layout

def test_invalid_side_preserves_snapshot():
    camera = _camera("right")
    with pytest.raises(ValueError, match="left_eye_side"):
        stereo_layout.apply_left_eye_side(camera, "auto")
    assert camera == _camera("right")

def test_full_only_legacy_camera():
    camera = _camera("left")
    streams = camera["streams"]
    streams["full_only"] = True
    del streams["left"]
    with pytest.raises(ValueError, match="Invalid camera layout"):
        stereo_layout.resolve_layout(camera)
    del streams["right"]
    assert stereo_layout.resolve_layout(camera, "left") == stereo_layout.resolve_layout(
        _camera("left"))
    assert stereo_layout.resolve_layout(camera) == stereo_layout.FRAME_LAYOUT
    del streams["full"]
    with pytest.raises(ValueError, match="Invalid camera layout"):
        stereo_layout.resolve_layout(camera)

@pytest.mark.parametrize("side", ["left", "right"])
def test_runtime_camera_snapshot(tmp_path, monkeypatch, side):
    source = tmp_path / "source.json"
    destination = tmp_path / "camera.json"
    source.write_text(json.dumps(_camera("right")), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [
        "stereo_layout.py", str(source), str(destination), "--device", "/dev/video5",
        "--calibration", "same.yaml", "--left-eye-side", side,
    ])
    stereo_layout.main()
    expected = _camera(side)
    expected["camera"]["device"] = "/dev/video5"
    expected["calibration"]["file"] = "same.yaml"
    assert json.loads(destination.read_text(encoding="utf-8")) == expected
    assert json.loads(source.read_text(encoding="utf-8")) == _camera("right")

@pytest.fixture
def prepare_launch(monkeypatch, tmp_path):
    """Evaluate real launch declarations and setup actions without visiting any nodes."""
    ros_actions = pytest.importorskip("launch_ros.actions")
    from ament_index_python import packages
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration

    def package_path(name):
        return str(BRINGUP.parent / name)

    # Keep real ROS Node initialization and observe its constructor arguments
    # without relying on private Node attributes or executing any processes.
    node_type = ros_actions.Node
    nodes = {}

    def capture_node(**options):
        nodes[options["executable"]] = options
        return node_type(**options)

    monkeypatch.setattr(ros_actions, "Node", capture_node)
    monkeypatch.setattr(packages, "get_package_prefix", package_path)
    monkeypatch.setattr(packages, "get_package_share_directory", package_path)

    def prepare(name, **options):
        nodes.clear()
        module = runpy.run_path(str(BRINGUP / "launch" / f"{name}_launch.py"))
        context = LaunchContext()
        options.setdefault("model_path", "model.onnx")
        context.launch_configurations.update(options)
        actions = []
        for action in module["generate_launch_description"]().entities:
            if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
                # ROS executes each setup action's children before the next sibling.
                for child in action.visit(context) or []:
                    actions.append(child)
                    if isinstance(child, SetLaunchConfiguration):
                        child.visit(context)
        return nodes.copy(), context, actions

    return prepare

@pytest.mark.parametrize("saving", [False, True])
def test_shutdown_timeouts_survive_launch_scope(prepare_launch, saving):
    """Shutdown timers must keep their values after leaving the parent launch group."""
    nodes, context, _ = prepare_launch(
        "vio_las2_mapping", enable_las2="false", slam_enabled="true",
        slam_map_save_directory="new_map" if saving else "",
        cosplace_config_file=__file__, cosplace_model_file=__file__, aliked_manifest_file=__file__,
        localization_shutdown_timeout_sec="120.0", sigterm_timeout="8.0", sigkill_timeout="6.0",
    )
    context.launch_configurations.clear()
    for executable in ("vio_node", "las2_node", "mapping_node"):
        options = nodes[executable]
        assert options["sigterm_timeout"] == ("120.0" if saving else "8.0")
        assert options["sigkill_timeout"] == ("10.0" if saving else "6.0")

def _check_las2(nodes, context, expected_side):
    from launch_ros.utilities import evaluate_parameters, normalize_parameters

    params = normalize_parameters(nodes["las2_node"]["parameters"])
    values = evaluate_parameters(context, params)[0]
    offsets = values["left_crop_x"], values["right_crop_x"]
    assert all(type(value) is int for value in offsets)
    assert offsets == ((160, 2080) if expected_side == "left" else (2080, 160))
    assert "left_eye_side" not in values

@pytest.mark.parametrize("launch", ["vio_las2_mapping", "stereo_las2_rtsp"])
@pytest.mark.parametrize("initial", ["left", "right"])
@pytest.mark.parametrize("requested", ["config", "left", "right"])
def test_live_las2_uses_camera_layout(tmp_path, prepare_launch, launch, initial, requested):
    path = tmp_path / "camera.json"
    path.write_text(json.dumps(_camera(initial)), encoding="utf-8")
    nodes, context, _ = prepare_launch(
        launch, camera_config_file=str(path), left_eye_side=requested)
    camera = nodes["camera_mpp_publisher"]["parameters"][0]
    assert camera["left_eye_side"].perform(context) == requested
    _check_las2(nodes, context, initial if requested == "config" else requested)

@pytest.mark.parametrize("requested", ["config", "left", "right"])
def test_external_las2_never_opens_camera_profile(tmp_path, prepare_launch, requested):
    nodes, context, _ = prepare_launch(
        "vio_las2_mapping", enable_camera="false", camera_config_file=str(tmp_path / "remote"),
        left_eye_side=requested)
    _check_las2(nodes, context, "left" if requested == "left" else "right")

def test_disabled_las2_skips_layout_checks(tmp_path, prepare_launch):
    path = tmp_path / "camera.json"
    path.write_text("{}", encoding="utf-8")
    prepare_launch("vio_las2_mapping", camera_config_file=str(path), enable_las2="false")
    with pytest.raises(ValueError, match="Invalid camera layout"):
        prepare_launch("vio_las2_mapping", camera_config_file=str(path))

def test_session_preflight_resolves_layout(tmp_path, prepare_launch):
    session = runpy.run_path(str(BRINGUP / "launch/vio_session_launch.py"))
    path = tmp_path / "camera.json"
    options = {"camera_config_file": str(path), "model_path": "model.onnx"}
    launch_file = BRINGUP / "launch/vio_las2_mapping_launch.py"
    path.write_text(json.dumps(_camera("left")), encoding="utf-8")
    values = session["validate_options"](options, launch_file)
    assert values["camera_config_file"] == str(path)
    assert "left_crop_x" not in values and "right_crop_x" not in values
    path.write_text("{}", encoding="utf-8")
    with pytest.raises(ValueError, match="Invalid camera layout"):
        session["validate_options"](options, launch_file)

@pytest.mark.parametrize("side", ["left", "right"])
def test_record_then_replay_uses_snapshot(tmp_path, prepare_launch, side):
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    session, output = tmp_path / "recorded", tmp_path / "replayed"
    source = tmp_path / "source.json"
    calibration = CAMERA_CONFIG.with_name("0.yaml")
    initial = "right" if side == "left" else "left"
    source.write_text(json.dumps(_camera(initial)), encoding="utf-8")
    _, record_context, record = prepare_launch(
        "vio_record", session_directory=str(session), camera_config_file=str(source),
        left_eye_side=side, calibration_file=str(calibration))
    assert json.loads(source.read_text(encoding="utf-8")) == _camera(initial)
    # Setup requires recorder artifacts but never decodes them.
    for name in ("camera0.mkv", "vio_frames.csv", "vio_frames.csv.summary.json", "manifest.json"):
        (session / name).touch()
    (session / "camera0_timestamps.txt").write_text("timestamp_ns\n1\n", encoding="utf-8")
    _, replay_context, replay = prepare_launch(
        "vio_replay", session_directory=str(session), output_directory=str(output),
        enable_replay_depth="true")
    for actions, directory, context in (
            (record, session, record_context), (replay, output, replay_context)):
        include = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
        arguments = {name: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                     for name, value in include.launch_arguments}
        if directory == session:
            assert arguments["camera_config_file"] == str(directory / "camera.json")
            assert arguments["left_eye_side"] == "config"
        else:
            assert arguments["left_eye_side"] == side
            assert "camera_config_file" not in arguments
        nodes, nested_context, _ = prepare_launch("vio_las2_mapping", **arguments)
        _check_las2(nodes, nested_context, side)
        assert stereo_layout.read_frame_layout(directory) == stereo_layout.resolve_layout(
            _camera(side))
        assert (directory / "calibration.yaml").read_bytes() == calibration.read_bytes()
