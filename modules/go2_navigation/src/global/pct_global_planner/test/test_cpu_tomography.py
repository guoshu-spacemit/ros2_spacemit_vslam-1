# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""PCT CPU scientific checks: terrain, headroom, PCD format and native route."""

import numpy as np
import pytest

from pct_global_planner.generate_tomogram import TomographyConfig, generate, read_pcd


def surface(ramp=False):
    x, y = np.meshgrid(np.arange(-1.5, 1.501, 0.025), np.arange(-1.0, 1.001, 0.025), indexing="ij")
    height = 0.2 * (x + 1.5) if ramp else np.zeros_like(x)
    return np.column_stack((x.ravel(), y.ravel(), height.ravel()))


def config():
    return TomographyConfig(kernel_size=3, safe_margin=0.0, inflation=0.0)


def test_flat_ground_preserves_height_and_zero_cost():
    payload = generate(surface(), config())
    data = payload["data"]
    center = (data.shape[2] // 2, data.shape[3] // 2)
    assert data.shape[0] == 5
    assert data[3, 0, center[0], center[1]] == pytest.approx(0.0)
    assert data[0, 0, center[0], center[1]] == pytest.approx(0.0)
    assert np.any(~np.isfinite(data[3]))  # unobserved margin remains unknown


def test_ramp_records_continuous_elevation_and_slope_cost():
    payload = generate(surface(ramp=True), config())
    data = payload["data"]
    assert data.shape[1] >= 2
    ground = data[3]
    free = np.isfinite(ground) & (data[0] < 20)
    assert np.ptp(ground[free]) > 0.5
    costs = data[0][free]
    assert np.median(costs) > 0.1  # ramp cost must differ from zero-cost flat ground
    assert np.all(costs >= 0)


def test_low_ceiling_blocks_ground_layer():
    floor = surface()
    ceiling = floor[(np.abs(floor[:, 0]) < 0.5) & (np.abs(floor[:, 1]) < 0.5)].copy()
    ceiling[:, 2] = 0.4  # below PCT interval_min=0.5
    payload = generate(np.vstack((floor, ceiling)), config())
    data = payload["data"]
    x, y = data.shape[2] // 2, data.shape[3] // 2
    assert data[3, 0, x, y] == pytest.approx(0.0)
    assert data[4, 0, x, y] == pytest.approx(0.4)
    assert data[0, 0, x, y] >= 49.9


def test_generated_ramp_works_with_original_native_multilayer_search(tmp_path):
    from pct_global_planner.tomogram import TomogramPlanner

    target = tmp_path / "ramp.npz"
    np.savez_compressed(target, **generate(surface(ramp=True), config()))
    planner = TomogramPlanner(
        target, clearance_enabled=False, snap_radius=0.15, snap_height_tolerance=0.1
    )
    route = planner.plan([-1.2, 0, 0.06], [1.2, 0, 0.54])
    assert len(route.layers) >= 2
    assert route.snapped_goal[2] - route.snapped_start[2] > 0.4
    assert route.length > 2.3
    assert np.max(np.abs(np.diff(route.points[:, 2]))) < 0.1


def pcd_header(encoding, count, *, mixed=False):
    return (
        "# .PCD v0.7\nVERSION .7\nFIELDS x y z intensity\n"
        + ("SIZE 4 8 4 2\nTYPE F F F U\n" if mixed else "SIZE 4 4 4 4\nTYPE F F F F\n")
        + f"COUNT 1 1 1 1\nWIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA {encoding}\n"
    ).encode()


def test_pcd_ascii_and_binary_xyz_agree(tmp_path):
    points = np.array([[1, 2, 3], [-0.5, 4.0, 0.0]], dtype=np.float32)
    ascii_path = tmp_path / "ascii.pcd"
    with ascii_path.open("wb") as stream:
        stream.write(pcd_header("ascii", len(points)))
        np.savetxt(stream, np.column_stack((points, [12, 42])))
    binary_path = tmp_path / "binary.pcd"
    records = np.zeros(
        len(points), dtype=[("x", "<f4"), ("y", "<f8"), ("z", "<f4"), ("intensity", "<u2")]
    )
    for index, axis in enumerate("xyz"):
        records[axis] = points[:, index]
    binary_path.write_bytes(pcd_header("binary", len(points), mixed=True) + records.tobytes())
    np.testing.assert_allclose(read_pcd(ascii_path), points)
    np.testing.assert_allclose(read_pcd(binary_path), points)


def test_compressed_and_truncated_pcd_are_rejected(tmp_path):
    target = tmp_path / "bad.pcd"
    target.write_bytes(pcd_header("binary_compressed", 1))
    with pytest.raises(ValueError, match="compressed"):
        read_pcd(target)
    target.write_bytes(pcd_header("binary", 2) + b"\x00" * 16)
    with pytest.raises(ValueError, match="truncated"):
        read_pcd(target)
