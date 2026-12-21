# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-11-30: Test the selection of reachable map elevations.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Meaningful geometry/format/retry checks against PCT's native C++ search."""

import warnings

import numpy as np
import pytest

from pct_global_planner.tomogram import PlanningError, TomogramPlanner, load_tomogram


def fixture_map(tmp_path, shape=(41, 31), wall=True):
    data = np.zeros((5, 1, *shape), dtype=np.float32)
    data[4] = 3.0
    data[0, :, 0, :] = data[0, :, -1, :] = 50.0
    data[0, :, :, 0] = data[0, :, :, -1] = 50.0
    if wall:
        data[0, 0, 19:22, 8:23] = 50.0
    path = tmp_path / "fixture.npz"
    np.savez(
        path,
        data=data,
        resolution=0.1,
        center=[0.0, 0.0],
        slice_h0=0.0,
        slice_dh=1.0,
        frame_id="world",
    )
    return path, data


def test_single_layer_native_search_detours_around_wall(tmp_path):
    path, data = fixture_map(tmp_path)
    planner = TomogramPlanner(path, snap_radius=0.1)
    route = planner.plan([-1.5, 0, 0], [1.5, 0, 0])
    assert route.length > 3.3
    assert np.max(np.abs(route.points[:, 1])) >= 0.8
    assert np.all(data[0][route.cells[:, 0], route.cells[:, 1], route.cells[:, 2]] <= 20)
    np.testing.assert_allclose(route.points[0], [-1.5, 0, 0])
    np.testing.assert_allclose(route.points[-1], [1.5, 0, 0])


def test_failed_native_search_does_not_poison_later_search(tmp_path):
    path, data = fixture_map(tmp_path, wall=False)
    data[0, 0, 20, :] = 50
    np.savez(path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=1.0)
    planner = TomogramPlanner(path, clearance_enabled=False)
    with pytest.raises(PlanningError, match="no route"):
        planner.plan([-1.5, 0, 0], [1.5, 0, 0])
    route = planner.plan([-1.5, 0, 0], [-1.0, 0.5, 0])
    assert len(route.points) >= 2


@pytest.mark.parametrize("cost_threshold", [20.0, 1e6])
@pytest.mark.parametrize("surface_adjacency", [False, True])
def test_unknown_ground_is_blocked(tmp_path, cost_threshold, surface_adjacency):
    path, data = fixture_map(tmp_path, wall=False)
    data[3, 0, 20, :] = np.nan
    np.savez(path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=1.0)
    planner = TomogramPlanner(
        path,
        clearance_enabled=False,
        cost_threshold=cost_threshold,
        surface_adjacency=surface_adjacency,
    )
    with pytest.raises(PlanningError, match="no route"):
        planner.plan([-1.5, 0, 0], [1.5, 0, 0])
    # A shorter unknown band must allow a valid detour even at a high threshold.
    data[3, 0, 20, :] = 0
    data[3, 0, 20, 8:23] = np.nan
    np.savez(path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=1.0)
    planner = TomogramPlanner(
        path,
        clearance_enabled=False,
        cost_threshold=cost_threshold,
        surface_adjacency=surface_adjacency,
    )
    route = planner.plan([-1.5, 0, 0], [1.5, 0, 0])
    assert np.all(np.isfinite(data[3][route.cells[:, 0], route.cells[:, 1], route.cells[:, 2]]))
    assert np.max(np.abs(route.points[:, 1])) >= 0.8
    assert route.length > 3.3


def test_endpoint_limits_and_invalid_map_are_rejected(tmp_path):
    path, _ = fixture_map(tmp_path)
    planner = TomogramPlanner(path, snap_radius=0.1, snap_height_tolerance=0.2)
    for pose in ([100, 0, 0], [0, 0, 0], [1.5, 0, 8], [np.nan, 0, 0]):
        with pytest.raises(PlanningError):
            planner.snap(pose)
    with warnings.catch_warnings(record=True) as emitted:
        with pytest.raises(PlanningError, match="blocked-cell"):
            TomogramPlanner(path, cost_threshold=np.finfo(np.float64).max)
        assert not emitted
    np.savez(
        path,
        data=np.zeros((4, 1, 5, 5)),
        resolution=0.1,
        center=[0.0, 0.0],
        slice_h0=0.0,
        slice_dh=1.0,
    )
    with pytest.raises(PlanningError, match="shape"):
        load_tomogram(path)


def test_npz_frame_mismatch(tmp_path):
    path, _ = fixture_map(tmp_path)
    with pytest.raises(PlanningError, match="frame"):
        load_tomogram(path, "odom")


def write_surface_map(tmp_path, data, name="surface.npz"):
    target = tmp_path / name
    np.savez(
        target,
        data=data,
        resolution=0.1,
        center=[0.0, 0.0],
        slice_h0=0.0,
        slice_dh=1.0,
        frame_id="world",
    )
    return target


def test_native_gateway_route_through_four_layers(tmp_path):
    data = np.zeros((5, 4, 19, 7), dtype=np.float32)
    data[0] = 50.0
    data[3] = np.nan
    data[4] = 3.0
    for layer in range(4):
        first_cell = 1 + 3 * layer
        last_cell = first_cell + 3
        data[0, layer, first_cell : last_cell + 1, 3] = 0.0
        data[3, layer, first_cell : last_cell + 1, 3] = 0.08 * layer
        if layer < 3:
            # The next layer has lower cost at the shared cell and rises by 8 cm.
            data[0, layer, last_cell, 3] = 50.0
    planner = TomogramPlanner(
        write_surface_map(tmp_path, data),
        clearance_enabled=False,
        snap_radius=0.01,
        snap_height_tolerance=0.01,
    )
    start = [-0.8, 0.0, 0.0]
    goal = [0.4, 0.0, 0.24]
    route = planner.plan(start, goal)
    assert set(route.layers) == {0, 1, 2, 3}
    np.testing.assert_allclose(route.points[[0, -1]], [start, goal], atol=1e-7)
    assert np.max(np.diff(route.points[:, 2])) <= 0.1


def test_surface_adjacency_connects_stairs_both_directions_without_gateways(tmp_path):
    data = np.zeros((5, 2, 19, 11), dtype=np.float32)
    data[0] = 50.0
    data[3] = np.nan
    data[4] = 10.0
    # A loop out of one room, up a staircase, and back to the same XY upstairs.
    # The overlap at height 1.2 has equal cost, so legacy PCT has no gateway.
    cells = [(2 + i, 2, i * 0.1) for i in range(13)]
    cells += [(14, j, 1.2 + (j - 2) * 0.1) for j in range(3, 7)]
    cells += [(i, 6, 1.6 + (14 - i) * (0.8 / 12)) for i in range(13, 1, -1)]
    cells += [(2, j, 2.4) for j in range(5, 1, -1)]
    for x, y, height in cells:
        for layer in [0, 1] if abs(height - 1.2) < 1e-8 else [int(height > 1.2)]:
            data[0, layer, x, y] = 0.0
            data[3, layer, x, y] = height
    target = write_surface_map(tmp_path, data)
    start = [-0.7, -0.3, 0.0]
    goal = [-0.7, -0.3, 2.4]
    # Implicit and explicit legacy defaults must retain their gateway behavior.
    for options in ({}, {"surface_adjacency": False}):
        legacy = TomogramPlanner(
            target, clearance_enabled=False, snap_radius=0.01, snap_height_tolerance=0.01, **options
        )
        with pytest.raises(PlanningError, match="no route"):
            legacy.plan(start, goal)
    planner = TomogramPlanner(
        target,
        clearance_enabled=False,
        snap_radius=0.01,
        snap_height_tolerance=0.01,
        surface_adjacency=True,
        max_step_height=0.15,
    )
    for begin, end in ((start, goal), (goal, start)):
        route = planner.plan(begin, end)
        np.testing.assert_allclose(route.points[0], begin, atol=1e-6)
        np.testing.assert_allclose(route.points[-1], end, atol=1e-6)
        assert len(route.layers) == 2
        assert len(route.points) > 25  # cannot jump between same-XY floors
        assert np.max(np.abs(np.diff(route.points[:, 2]))) <= 0.15 + 1e-7
        assert np.all(data[0][tuple(route.cells.T)] <= planner.cost_threshold)
    for begin, expected in (([-0.6, -0.3, 0.1], start), ([-0.7, -0.2, 2.4], goal)):
        route = planner.plan(begin, start[:2], goal_from_map=True)
        np.testing.assert_allclose(route.snapped_goal, expected, atol=1e-6)


def test_surface_adjacency_does_not_jump_between_overlapping_floors(tmp_path):
    data = np.zeros((5, 2, 9, 9), dtype=np.float32)
    data[3, 1] = 2.4
    data[4] = 10.0
    target = write_surface_map(tmp_path, data)
    planner = TomogramPlanner(
        target,
        clearance_enabled=False,
        snap_radius=0.01,
        snap_height_tolerance=0.01,
        surface_adjacency=True,
    )
    with pytest.raises(PlanningError, match="no route"):
        planner.plan([0, 0, 0], [0, 0, 2.4])
    assert planner.plan([0, 0, 0], [0.2, 0, 0]).length == pytest.approx(0.2)


def test_map_goal_can_select_a_reachable_elevation_beyond_the_z_tolerance(tmp_path):
    data = np.zeros((5, 2, 27, 17), dtype=np.float32)
    data[0] = 50.0
    data[3] = np.nan
    data[4] = 5.0
    for row in range(2, 25):
        height = max(0, min(row - 5, 8)) * 0.1
        layer = int(height > 0.4)
        data[0, layer, row, 6:11] = 0.0
        data[3, layer, row, 6:11] = height
    planner = TomogramPlanner(
        write_surface_map(tmp_path, data),
        surface_adjacency=True,
        max_step_height=0.22,
        binary_traversability=True,
        snap_radius=0.6,
        snap_height_tolerance=0.3,
    )
    start = (-1.0, 0.0, 0.0)
    goal = (1.0, 0.0, 0.0)
    with pytest.raises(PlanningError, match="height snapping limits"):
        planner.plan(start, goal)
    route = planner.plan(start, goal, goal_from_map=True)
    np.testing.assert_allclose(route.snapped_goal, [1.0, 0.0, 0.8], atol=1e-7)
    assert route.layers == [0, 1]
    assert np.max(np.abs(np.diff(route.points[:, 2]))) < 0.22
    with pytest.raises(PlanningError, match="height snapping limits"):
        planner.plan((-1.0, 0.0, -1.0), goal, goal_from_map=True)


def test_map_goal_prefers_reachable_surfaces_and_skips_disconnected_ones(tmp_path):
    data = np.zeros((5, 2, 19, 9), dtype=np.float32)
    data[0] = 50.0
    data[3, 1] = 2.4
    data[4] = 10.0
    data[0, 0, 2:10, 4] = 0.0
    data[0, 1, 8:14, 4] = 0.0
    planner = TomogramPlanner(
        write_surface_map(tmp_path, data),
        surface_adjacency=True,
        snap_radius=0.15,
    )
    lower_start = (-0.5, 0.0, 0.0)
    upper_start = (0.4, 0.0, 2.4)
    # The nearest XYZ surface to the click has no path from the lower part of the map.
    lower_route = planner.plan(lower_start, (0.1, 0.0, 2.4), goal_from_map=True)
    np.testing.assert_allclose(lower_route.snapped_goal, [0.0, 0.0, 0.0])
    with pytest.raises(PlanningError, match="No reachable ground"):
        planner.plan(lower_start, (0.4, 0.0), goal_from_map=True)
    upper_route = planner.plan(upper_start, (0.0, 0.0, -99.0), goal_from_map=True)
    np.testing.assert_allclose(upper_route.snapped_goal, [0.0, 0.0, 2.4], atol=1e-7)
    lower_route_again = planner.plan(lower_start, (0.0, 0.0), goal_from_map=True)
    np.testing.assert_allclose(lower_route_again.snapped_goal, [0.0, 0.0, 0.0])


def test_surface_search_keeps_layer_alias_states_with_subvoxel_height_difference(tmp_path):
    data = np.zeros((5, 2, 9, 5), dtype=np.float32)
    data[0] = 50.0
    data[3] = np.nan
    data[4] = 10.0
    for layer, x, height in ((0, 3, 0.0), (0, 2, 0.0), (1, 3, 0.04), (1, 4, 0.22)):
        data[0, layer, x, 2] = 0.0
        data[3, layer, x, 2] = height
    target = write_surface_map(tmp_path, data)
    planner = TomogramPlanner(
        target,
        clearance_enabled=False,
        snap_radius=0.01,
        snap_height_tolerance=0.01,
        surface_adjacency=True,
        max_step_height=0.2,
    )
    # A(0m) cannot step directly to C(.22m); visit the left neighbor then return
    # through alias B(.04m), which shares A's legacy integer height voxel.
    route = planner.plan([-0.1, 0, 0], [0, 0, 0.22])
    aliases = route.cells[(route.cells[:, 1] == 3) & (route.cells[:, 2] == 2), 0]
    assert set(aliases) == {0, 1}
    assert np.max(np.abs(np.diff(route.points[:, 2]))) <= 0.2


def test_surface_mode_strictly_blocks_high_cost_gateways_and_can_be_disabled():
    from pct_global_planner import _native

    cost = np.full((5, 9), 50.0)
    cost[2, 1:8] = 0.0
    cost[2, 4] = 50.0
    height = np.zeros_like(cost)
    gateway = np.zeros_like(cost)
    gateway[2, 4] = 2.0
    native = _native.Astar()
    native.init(20.0, 1, 0.1, 1.0, cost, height, gateway)
    start, goal = np.array([0, 1, 2], dtype=np.int32), np.array([0, 7, 2], dtype=np.int32)
    assert native.search(start, goal)  # original gateway cost exception retained
    native.set_surface_adjacency(True, 0.3)
    assert not native.search(start, goal)
    native.set_surface_adjacency(False, 0.3)
    assert native.search(start, goal)
    for invalid in (0.0, -0.1, np.nan, np.inf):
        with pytest.raises(ValueError, match="max_step_height"):
            native.set_surface_adjacency(True, invalid)


@pytest.mark.parametrize("max_step_height", [0.0, -0.1, np.nan, np.inf])
def test_invalid_surface_step_limit_is_rejected(tmp_path, max_step_height):
    target, _ = fixture_map(tmp_path)
    with pytest.raises(PlanningError, match="max_step_height"):
        TomogramPlanner(target, surface_adjacency=True, max_step_height=max_step_height)
