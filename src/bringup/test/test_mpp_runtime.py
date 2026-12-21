"""Check ROS launch and shell selection of the camera SDK runtime."""

import os
from pathlib import Path
import runpy
import subprocess

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
CURRENT = "libspacemit_mpp.so.1"
LEGACY = "libmpp.so.1"

@pytest.mark.parametrize("names", [(CURRENT,), (LEGACY,), (CURRENT, LEGACY)])
def test_camera_preload_agrees_with_shell(tmp_path, monkeypatch, names):
    library_dir = tmp_path / "lib"
    library_dir.mkdir()
    for name in names:
        (library_dir / name).touch()
    monkeypatch.setenv("MPP_LIBRARY_DIR", str(library_dir))
    selected = runpy.run_path(str(SCRIPTS / "mpp_runtime.py"))["get_mpp_preload"]()
    assert selected == str(library_dir / names[0])
    script = 'source "$1" && spacemit_robot_sdk_paths "$2" && printf %s "$SPACEMIT_MPP_LIBRARY"'
    result = subprocess.run(
        ["bash", "-c", script, "bash", str(SCRIPTS / "sdk_paths.sh"), str(tmp_path)],
        env={"PATH": os.environ["PATH"], "HOME": str(tmp_path)}, text=True,
        capture_output=True, check=True,
    )
    assert result.stdout == selected

def test_camera_prefix_precedes_library_path(tmp_path, monkeypatch):
    packages = pytest.importorskip("ament_index_python.packages")
    monkeypatch.setattr(packages, "get_package_prefix", lambda package: str(tmp_path))
    monkeypatch.delenv("MPP_LIBRARY_DIR", raising=False)
    monkeypatch.setenv("LD_LIBRARY_PATH", str(tmp_path))
    resolve = runpy.run_path(str(SCRIPTS / "mpp_runtime.py"))["get_mpp_preload"]
    assert resolve() == CURRENT
    (tmp_path / CURRENT).touch()
    assert resolve() == str(tmp_path / CURRENT)
    prefix_lib = tmp_path / "lib"
    prefix_lib.mkdir()
    (prefix_lib / LEGACY).touch()
    assert resolve() == str(prefix_lib / LEGACY)
    monkeypatch.setenv("MPP_LIBRARY_DIR", str(tmp_path))
    assert resolve() == str(tmp_path / CURRENT)
