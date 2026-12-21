"""Resolve physical eye crops in original-order USB frames for LAS2 and MJPEG imports."""

import json
from pathlib import Path

FRAME_WIDTH = 4000
FRAME_HEIGHT = 1200
EYE_WIDTH = 1920
EYE_OFFSETS = (FRAME_WIDTH - 2 * EYE_WIDTH, FRAME_WIDTH - EYE_WIDTH)
# Recordings made before camera.json was saved placed cam0 on the right.
FRAME_LAYOUT = {
    "band": (0, EYE_OFFSETS[0]),
    "right": EYE_OFFSETS,
    "left": (EYE_OFFSETS[1], FRAME_WIDTH),
}

def _pixel_fields(block, *names):
    """Read integer pixels without silently truncating floats or accepting JSON booleans."""
    pixels = tuple(block[name] for name in names)
    if any(type(pixel) is not int for pixel in pixels):
        raise ValueError(f"expected integer pixels for {', '.join(names)}")
    return pixels

def _select_side(layout, left_eye_side):
    """Resolve a cam0 override without mutating the legacy layout or input camera."""
    if left_eye_side not in ("config", "left", "right"):
        raise ValueError("left_eye_side must be config, left or right")
    if left_eye_side != "config" and get_left_eye_side(layout) != left_eye_side:
        return {**layout, "left": layout["right"], "right": layout["left"]}
    return layout.copy()

def resolve_layout(camera, left_eye_side="config"):
    """Return half-open column ranges for a 4000x1200 JSON config without changing it.

    left_eye_side selects the position of cam0 in the raw frame. 'config' keeps
    the supplied crop order. Invalid or ambiguous geometry raises ValueError.
    """
    try:
        if _pixel_fields(camera["camera"], "width", "height") != (FRAME_WIDTH, FRAME_HEIGHT):
            raise ValueError("expected a 4000x1200 camera")
        streams = camera["streams"]
        if not isinstance(streams, dict):
            raise ValueError("expected a streams object")
        fields = ("x", "y", "width", "height")
        full = streams.get("full", {})
        if not isinstance(full, dict):
            raise ValueError("expected an object for the full stream")
        if "crop" in full and _pixel_fields(full["crop"], *fields) != (
                0, 0, FRAME_WIDTH, FRAME_HEIGHT):
            raise ValueError("full crop must cover the complete 4000x1200 frame")
        # Match camera_io's legacy full-only USB profiles. Reject partial eye layouts.
        if (streams.get("full_only") is True and "crop" in full
                and "left" not in streams and "right" not in streams):
            return _select_side(FRAME_LAYOUT, left_eye_side)
        layout = {"band": FRAME_LAYOUT["band"]}
        for eye in ("left", "right"):
            offset, top, width, height = _pixel_fields(streams[eye]["crop"], *fields)
            if offset not in EYE_OFFSETS or (top, width, height) != (0, EYE_WIDTH, FRAME_HEIGHT):
                raise ValueError(f"expected a 1920x1200 {eye} crop at x=160 or 2080 and y=0")
            layout[eye] = (offset, offset + width)
        if layout["left"] == layout["right"]:
            raise ValueError("left and right crops overlap")
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"Invalid camera layout: {error}") from error
    return _select_side(layout, left_eye_side)

def get_left_eye_side(layout):
    """Return 'left' or 'right' for the cam0 range of a resolved layout."""
    return "left" if layout["left"][0] < layout["right"][0] else "right"

def las2_crop_parameters(layout):
    """Return the two integer source offsets consumed by the LAS2 USB preprocessor."""
    return {"left_crop_x": layout["left"][0], "right_crop_x": layout["right"][0]}

def configure_las2_layout(context, *, enable_camera=True):
    """Set private ROS launch values for a local camera or an external full-frame feed.

    An external producer may hold the only copy of its camera JSON. With no explicit
    cam0 side, preserve the legacy external order (left x=2080, right x=160).
    Replay passes the actual cam0 side from the recording snapshot.
    """
    from launch.actions import SetLaunchConfiguration
    from launch.substitutions import LaunchConfiguration

    side = LaunchConfiguration("left_eye_side").perform(context)
    if enable_camera:
        path = Path(LaunchConfiguration("camera_config_file").perform(context))
        layout = resolve_layout(json.loads(path.read_text(encoding="utf-8")), side)
    else:
        layout = _select_side(FRAME_LAYOUT, side)
    return [SetLaunchConfiguration(f"_las2_{name}", str(offset))
            for name, offset in las2_crop_parameters(layout).items()]

def apply_left_eye_side(camera, left_eye_side):
    """Apply a live override in place before writing a recording's camera.json.

    Leave topics, intrinsics and IMU data attached to the same physical cameras.
    Unmodified profiles can still describe other sensors when LAS2 is disabled.
    """
    if left_eye_side == "config":
        return
    layout = resolve_layout(camera, left_eye_side)
    if "left" not in camera["streams"]:
        if layout == FRAME_LAYOUT:
            return
        raise ValueError("Saving a custom full-only eye order requires both eye crops")
    for eye in ("left", "right"):
        camera["streams"][eye]["crop"]["x"] = layout[eye][0]

def read_frame_layout(session, camera_config=None):
    """Read an explicit camera JSON or a recording snapshot and return its eye ranges.

    A missing legacy snapshot uses the historical right-side cam0. An explicitly
    selected file must exist even when the session also has a camera snapshot.
    """
    path = (Path(camera_config).expanduser() if camera_config is not None
            else Path(session) / "camera.json")
    try:
        camera = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        if camera_config is None and not path.is_symlink():
            return FRAME_LAYOUT.copy()
        raise
    return resolve_layout(camera)

def main():
    """Write a live camera snapshot for the RTSP launchers using their selected device."""
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--device", required=True)
    parser.add_argument("--calibration", required=True)
    parser.add_argument("--left-eye-side", choices=("config", "left", "right"), default="config")
    args = parser.parse_args()
    if args.source.resolve() == args.destination.resolve():
        parser.error("Use a separate destination for the runtime camera snapshot")
    try:
        camera = json.loads(args.source.read_text(encoding="utf-8"))
        apply_left_eye_side(camera, args.left_eye_side)
        camera["camera"]["device"] = args.device
        camera["calibration"]["file"] = args.calibration
        args.destination.write_text(json.dumps(camera, indent=2) + "\n", encoding="utf-8")
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))

if __name__ == "__main__":
    main()
