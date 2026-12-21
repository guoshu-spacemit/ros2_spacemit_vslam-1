"""Select a ROS RTSP node only when an application requested streaming."""

from ament_index_python.packages import PackageNotFoundError, get_package_prefix

def configure_rtsp_node(options, backend):
    """Update Node options in place for auto, mpp_rtsp, or rtsp_preview.

    Keep the installed MPP producer on existing systems. The standalone preview
    package does not declare the legacy overlay switch.
    """
    candidates = ("mpp_rtsp", "rtsp_preview") if backend == "auto" else (backend,)
    for package in candidates:
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            continue
        options["package"] = package
        options["executable"] = f"{package}_node"
        if package == "mpp_rtsp":
            options["parameters"][0]["overlay_enabled"] = False
        return
    raise RuntimeError(f"RTSP requires an installed ROS package: {' or '.join(candidates)}")
