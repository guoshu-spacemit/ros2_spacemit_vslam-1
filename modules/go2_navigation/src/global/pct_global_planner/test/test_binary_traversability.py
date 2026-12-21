# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-11-30: Cover the soft traversal cost model.
# 2026-12-01: Check graded costs below the legacy step cost floor.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Validate passability, soft obstacle costs, and route preference in binary PCT."""

import hashlib

import numpy as np
import pytest

from pct_global_planner.cost_map import build_binary_cost_map
from pct_global_planner.tomogram import PlanningError, TomogramPlanner


def saved_map(tmp_path):
    data = np.zeros((5, 1, 3, 5), dtype=np.float64)
    data[0, 0] = [
        [0.0, 5.0, 10.0, 20.0, 37.5],
        [49.99, 50.0, 51.0, np.nan, -1.0],
        [0.0, 5.0, 10.0, 20.0, 49.999999],
    ]
    data[3, 0, 2, 0] = np.nan
    data[4] = 0.01  # Binary mode does not reclassify saved ground by headroom.
    path = tmp_path / "original.npz"
    np.savez_compressed(
        path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=0.4
    )
    return path, data


def test_only_saved_barrier_and_missing_ground_determine_passability(tmp_path):
    path, data = saved_map(tmp_path)
    before = hashlib.sha256(path.read_bytes()).hexdigest()
    planner = TomogramPlanner(path, binary_traversability=True, surface_adjacency=True)
    expected = np.isfinite(data[3]) & np.isfinite(data[0]) & (data[0] >= 0) & (data[0] < 50)
    np.testing.assert_array_equal(planner.traversable, expected)
    assert np.all(planner.search_cost[expected] == 0)
    assert np.all(planner.search_cost[~expected] > planner.cost_threshold)
    assert np.all(planner.gateway == 0)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == before


def test_old_cost_and_clearance_options_cannot_bias_binary_nodes(tmp_path):
    path, _ = saved_map(tmp_path)
    results = []
    for threshold, weight, clearance in [(0.0, 0.0, False), (20.0, 100.0, True)]:
        planner = TomogramPlanner(
            path,
            binary_traversability=True,
            surface_adjacency=True,
            cost_threshold=threshold,
            step_cost_weight=weight,
            clearance_enabled=clearance,
            clearance_cost=1000.0,
        )
        results.append((planner.traversable, planner.search_cost))
    for first, second in zip(*results):
        np.testing.assert_array_equal(first, second)


def test_obstacle_band_uses_explicit_hard_cells_and_matches_only_same_surface():
    raw_cost = np.zeros((3, 7, 7))
    ground = np.zeros_like(raw_cost)
    ground[2] = 2.4
    raw_cost[0, 1, 3] = 50.0
    ground[0, 1, 3] = np.nan
    ground[2, 5, 5] = np.nan

    cost_map = build_binary_cost_map(raw_cost, ground, 0.1, obstacle_inflation_radius_m=0.3)

    assert cost_map[0, 1, 3] == 50.0
    assert cost_map[2, 5, 5] == 50.0
    np.testing.assert_array_equal(cost_map[:, 4, 3], [20.0, 20.0, 0.0])
    np.testing.assert_array_equal(cost_map[:, 4, 4], [0.0, 0.0, 0.0])
    assert cost_map[2, 5, 4] == 0.0


def test_graded_band_decays_and_uses_maximum_only_for_same_surface_aliases():
    raw_cost = np.zeros((3, 2, 13))
    ground = np.zeros_like(raw_cost)
    raw_cost[0, :, 0] = 50.0
    raw_cost[1, :, 11] = 50.0
    ground[2] = 2.4
    ground[2, 0, 2] = np.nan

    cost_map = build_binary_cost_map(
        raw_cost,
        ground,
        0.1,
        obstacle_inflation_radius_m=1.0,
        obstacle_inflation_cost=30.0,
        obstacle_inflation_decay_length_m=0.4,
    )

    assert cost_map[0, 0, 0] == 50.0
    assert cost_map[0, 0, 1] == 30.0
    assert 30.0 > cost_map[0, 0, 2] > cost_map[0, 0, 3] > 0.0
    assert cost_map[0, 0, 11] == 0.0
    assert cost_map[1, 0, 11] == 50.0
    np.testing.assert_array_equal(cost_map[0, 0, 1:11], cost_map[1, 0, 1:11])
    assert cost_map[0, 0, 9] == pytest.approx(cost_map[0, 0, 2])
    assert cost_map[2, 0, 2] == 50.0
    assert cost_map[2, 0, 3] == 0.0

    raw_cost[1] = 0.0
    cost_map = build_binary_cost_map(
        raw_cost,
        ground,
        0.1,
        obstacle_inflation_radius_m=1.0,
        obstacle_inflation_cost=30.0,
        obstacle_inflation_decay_length_m=0.4,
    )
    assert cost_map[0, 0, 9] > 0.0
    np.testing.assert_array_equal(cost_map[:2, 0, 10:], 0.0)


@pytest.mark.parametrize("narrow", [False, True])
def test_weighted_binary_search_prefers_clearance_but_retains_soft_passage(tmp_path, narrow):
    data = np.zeros((5, 1, 21, 15))
    data[0, 0, :, 5] = 50.0
    data[4] = 3.0
    if narrow:
        data[3, 0, :, :7] = np.nan
        data[3, 0, :, 8:] = np.nan
    path = tmp_path / "wall.npz"
    np.savez(path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=1.0)
    options = dict(binary_traversability=True, surface_adjacency=True, snap_radius=0.05)
    baseline = TomogramPlanner(path, **options)
    weighted = TomogramPlanner(
        path, **options, step_cost_weight=0.25, obstacle_inflation_radius_m=0.3
    )
    start = (-0.8, 0.0, 0.0)
    goal = (0.8, 0.0, 0.0)

    baseline_route = baseline.plan(start, goal, goal_from_map=True)
    weighted_route = weighted.plan(start, goal, goal_from_map=True)

    np.testing.assert_array_equal(weighted.traversable, baseline.traversable)
    np.testing.assert_allclose(weighted_route.points[[0, -1]], [start, goal])
    assert np.all(weighted.traversable[tuple(weighted_route.cells.T)])
    base_band = np.count_nonzero(weighted.search_cost[tuple(baseline_route.cells.T)] == 20.0)
    weighted_band = np.count_nonzero(weighted.search_cost[tuple(weighted_route.cells.T)] == 20.0)
    if narrow:
        assert weighted_band == len(weighted_route.cells)
    else:
        assert weighted_band < base_band / 2
        assert weighted_route.length > baseline_route.length


def test_graded_binary_search_uses_costs_below_the_legacy_floor(tmp_path):
    data = np.zeros((5, 1, 31, 11))
    data[0, 0, :, [1, 9]] = 50.0
    data[4] = 3.0
    path = tmp_path / "corridor.npz"
    np.savez(path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=1.0)
    options = dict(binary_traversability=True, surface_adjacency=True, snap_radius=0.05)
    baseline = TomogramPlanner(path, **options)
    graded = TomogramPlanner(
        path,
        **options,
        step_cost_weight=0.1,
        obstacle_inflation_radius_m=1.0,
        obstacle_inflation_cost=30.0,
        obstacle_inflation_decay_length_m=0.4,
    )
    start = baseline.grid_to_world(0, 2, 3)
    goal = baseline.grid_to_world(0, 28, 3)

    np.testing.assert_array_equal(graded.traversable, baseline.traversable)
    np.testing.assert_array_equal(baseline.plan(start, goal).cells[:, 2], 3)
    center_cells = graded.plan(start, goal).cells[:, 2]
    assert np.count_nonzero(center_cells == 5) > len(center_cells) / 2


def test_weighted_binary_requires_effective_native_step_penalty(tmp_path):
    path, _ = saved_map(tmp_path)
    with pytest.raises(PlanningError, match="step_cost_weight"):
        TomogramPlanner(
            path,
            binary_traversability=True,
            surface_adjacency=True,
            obstacle_inflation_radius_m=0.3,
            step_cost_weight=0.1,
        )


def test_binary_mode_requires_actual_surface_adjacency(tmp_path):
    path, _ = saved_map(tmp_path)
    with pytest.raises(PlanningError, match="surface_adjacency"):
        TomogramPlanner(path, binary_traversability=True)


def test_smoothing_cannot_enable_legacy_cost_routing(tmp_path):
    path, _ = saved_map(tmp_path)
    with pytest.raises(PlanningError, match="binary_traversability"):
        TomogramPlanner(path, smooth_path=True)


def test_smoothing_rejection_retains_a_found_bent_route(tmp_path, monkeypatch):
    # Exercise the postprocessing fallback only, without running a path search.
    data = np.zeros((5, 1, 5, 5))
    data[4] = 3.0
    path = tmp_path / "bend.npz"
    np.savez_compressed(
        path, data=data, resolution=0.1, center=[0.0, 0.0], slice_h0=0.0, slice_dh=0.4
    )
    planner = TomogramPlanner(
        path, binary_traversability=True, surface_adjacency=True, smooth_path=True
    )
    found = np.array([[0, 1, 1], [0, 1, 2], [0, 1, 3], [0, 2, 3], [0, 3, 3]], dtype=np.int32)

    class FoundRoute:
        def search(self, start, goal):
            return True

        def get_result_matrix(self):
            return found[1:]

    def rejected_smoothing(*args, **kwargs):
        raise ValueError("conservative postprocessing rejected a corner")

    from pct_global_planner import _path_smoothing

    monkeypatch.setattr(_path_smoothing, "smooth_surface_path", rejected_smoothing)
    planner.native = FoundRoute()
    result = planner.plan(planner.grid_to_world(*found[0]), planner.grid_to_world(*found[-1]))
    np.testing.assert_array_equal(result.cells, found)
    np.testing.assert_array_equal(result.points, result.raw_points)
