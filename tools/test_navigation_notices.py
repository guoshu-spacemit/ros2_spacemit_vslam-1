"""Check source and installed license notices for Go2 ROS packages."""

from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

APP = Path(__file__).resolve().parents[1]
NAVIGATION = APP / "modules/go2_navigation"
SCAN = NAVIGATION / "src/local/scan_planner"
PCT = NAVIGATION / "src/global/pct_global_planner"


def test_source_license_paths():
    """Check the SDK manifest against the licenses declared by its navigation packages."""
    licenses = ET.parse(APP / "package.xml").findall("license")
    navigation_licenses = {
        tag.text
        for package in (NAVIGATION / "src").rglob("package.xml")
        for tag in ET.parse(package).findall("license")
    }
    assert navigation_licenses <= {tag.text for tag in licenses}
    for tag in licenses:
        assert (APP / tag.attrib["file"]).is_file()


def test_scan_license_coverage():
    """Keep the two MIT attributions separate from the licenses covering the planners."""
    app_licenses = ET.parse(APP / "package.xml").findall("license")
    mit_files = {APP / tag.attrib["file"] for tag in app_licenses if tag.text == "MIT"}
    notice = (APP / "NOTICE").read_text(encoding="utf-8")
    for package, filename, author in (
        ("plan_env", "cubes_mit.txt", "Kevin Reid"),
        ("bspline_opt", "lbfgs_mit.txt", "Zhepei Wang"),
    ):
        tags = ET.parse(SCAN / package / "package.xml").findall("license")
        assert {"Apache-2.0", "GPL-3.0-only", "MIT"} <= {tag.text for tag in tags}
        license_path = NAVIGATION / "LICENSES" / filename
        assert license_path in mit_files
        assert str(license_path.relative_to(APP)) in notice
        assert author in license_path.read_text(encoding="utf-8")


def test_pct_licenses():
    """Check the PCT source license and the binding library's binary redistribution terms."""
    tags = ET.parse(PCT / "package.xml").findall("license")
    assert "GPL-2.0-or-later" in {tag.text for tag in tags}
    assert "pybind11_bsd.txt" in (PCT / "NOTICE").read_text(encoding="utf-8")
    pybind11 = (PCT / "pybind11_bsd.txt").read_text(encoding="utf-8")
    assert "Wenzel Jakob" in pybind11
    assert "Redistributions in binary form" in pybind11


def test_installed_navigation_notices(tmp_path):
    """Verify each relative link without relying on neighboring ROS packages or the source tree."""
    build = tmp_path / "build"
    prefix = tmp_path / "install"
    project = tmp_path / "CMakeLists.txt"
    project.write_text(
        "cmake_minimum_required(VERSION 3.16)\n"
        "project(notice_install NONE)\n"
        f'include("{NAVIGATION}/install_notices.cmake")\n'
        'spacemit_install_go2_notices("share/scan_planner")\n',
        encoding="utf-8",
    )
    subprocess.run(["cmake", "-S", tmp_path, "-B", build], check=True)
    subprocess.run(["cmake", "--install", build, "--prefix", prefix], check=True)
    installed = prefix / "share/scan_planner"
    index = "THIRD_PARTY_NOTICES.md"
    assert (installed / index).read_bytes() == (NAVIGATION / index).read_bytes()
    notice = (installed / index).read_text(encoding="utf-8")
    paths = re.findall(r"\]\((?!https?://)([^)#]+)", notice)
    required = {
        "LICENSES/GPL-3.0.txt",
        "LICENSES/cubes_mit.txt",
        "LICENSES/lbfgs_mit.txt",
        "src/global/pct_global_planner/pybind11_bsd.txt",
        "src/global/pct_global_planner/vendor/pct/NOTICE",
    }
    assert required <= set(paths)
    for path in paths:
        assert (installed / path).resolve().is_relative_to(installed.resolve())
        assert (installed / path).read_bytes() == (NAVIGATION / path).read_bytes()
