"""Locate the MPP shared library for camera preloading in ROS launch and shell scripts."""

import os
from pathlib import Path

MPP_SONAMES = ("libspacemit_mpp.so.1", "libmpp.so.1")

def get_mpp_preload():
    """Return the selected SDK's library path or the current SONAME for system lookup.

    An explicit MPP_LIBRARY_DIR takes precedence, including when a script needs
    to report a missing library in that directory. Prefer the new name if both
    generations are present in the same SDK.
    """
    directory = os.environ.get("MPP_LIBRARY_DIR")
    if directory:
        directories = [Path(directory)]
    else:
        from ament_index_python.packages import get_package_prefix

        directories = [Path(get_package_prefix("camera_io")) / "lib"]
        directories.extend(
            Path(entry) for entry in os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
            if entry
        )
    for folder in directories:
        for name in MPP_SONAMES:
            candidate = folder / name
            if candidate.is_file():
                return str(candidate)
    return str(Path(directory) / MPP_SONAMES[0]) if directory else MPP_SONAMES[0]

if __name__ == "__main__":
    print(get_mpp_preload())
