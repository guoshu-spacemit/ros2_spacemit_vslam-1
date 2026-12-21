# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-11-30: Test smoothing with soft costs.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Synthetic checks for visibility shortcuts and collision-checked XY rounding."""

import numpy as np
import pytest

from pct_global_planner._path_smoothing import smooth_surface_path


def scene(shape=(12, 12), layers=1):
    return {
        "ground": np.zeros((layers, *shape)),
        "traversable": np.ones((layers, *shape), dtype=bool),
        "resolution": 0.1,
        "max_step_height": 0.22,
    }


def route(vertices):
    xy = [tuple(vertices[0])]
    for target in vertices[1:]:
        delta = np.asarray(target) - xy[-1]
        assert np.count_nonzero(delta) == 1
        start = np.asarray(xy[-1])
        xy.extend(
            tuple(start + np.sign(delta) * step)
            for step in range(1, int(np.max(np.abs(delta))) + 1)
        )
    return np.column_stack((np.zeros(len(xy), dtype=int), np.asarray(xy)))


def points_for(cells, data):
    return np.column_stack((cells[:, 1:] * data["resolution"], data["ground"][tuple(cells.T)]))


def run(cells, data):
    before_ground = data["ground"].copy()
    before_mask = data["traversable"].copy()
    original = points_for(cells, data)
    points, owners = smooth_surface_path(original, cells, **data)
    np.testing.assert_array_equal(data["ground"], before_ground)
    np.testing.assert_array_equal(data["traversable"], before_mask)
    assert points.shape == owners.shape and points.shape[1] == 3
    np.testing.assert_array_equal(points[[0, -1]], original[[0, -1]])
    np.testing.assert_array_equal(owners[[0, -1]], cells[[0, -1]])
    assert np.all(data["traversable"][tuple(owners.T)])
    np.testing.assert_allclose(points[:, 2], data["ground"][tuple(owners.T)], rtol=0.0, atol=1e-10)
    assert np.max(np.abs(np.diff(points[:, 2]))) <= data["max_step_height"] + 1e-9
    assert np.all(np.abs(points[:, :2] / data["resolution"] - owners[:, 1:]) <= 0.5 + 1e-8)
    return points, owners


def intersects_cell(start, end, cell, resolution):
    """Independent slab intersection against a closed blocked grid square."""
    lower, upper = (np.asarray(cell) - 0.5) * resolution, (np.asarray(cell) + 0.5) * resolution
    begin, finish = 0.0, 1.0
    for axis in range(2):
        delta = end[axis] - start[axis]
        if abs(delta) < 1e-14:
            if not lower[axis] <= start[axis] <= upper[axis]:
                return False
            continue
        times = sorted(((lower[axis] - start[axis]) / delta, (upper[axis] - start[axis]) / delta))
        begin, finish = max(begin, times[0]), min(finish, times[1])
        if begin > finish + 1e-12:
            return False
    return True


def assert_avoids(points, blocked, resolution):
    for start, end in zip(points[:-1], points[1:]):
        for cell in blocked:
            assert not intersects_cell(start, end, cell, resolution)


def xy_turns(points):
    delta = np.diff(points[:, :2], axis=0)
    delta = delta[np.linalg.norm(delta, axis=1) > 1e-10]
    angles = np.arctan2(delta[:, 1], delta[:, 0])
    return np.rad2deg(np.abs(np.angle(np.exp(1j * np.diff(angles)))))


def test_open_corridor_becomes_a_straight_ground_following_path():
    data = scene()
    cells = route([(1, 2), (2, 2), (2, 3), (4, 3), (4, 2), (8, 2)])
    points, _ = run(cells, data)
    np.testing.assert_allclose(points[:, 1], 0.2, atol=1e-12)
    assert np.sum(xy_turns(points)) < 1e-6


def test_soft_band_keeps_free_route_clear_while_simplifying_its_detour():
    data = scene()
    cells = route([(2, 4), (2, 7), (8, 7), (8, 4)])
    cost = np.zeros_like(data["ground"])
    cost[0, 4:7, 3:5] = 20.0
    _, unrestricted_owners = run(cells, data)
    assert np.any(cost[tuple(unrestricted_owners.T)] == 20.0)

    points, owners = run(cells, {**data, "surface_cost": cost})
    assert np.all(cost[tuple(owners.T)] == 0.0)
    raw_length = (len(cells) - 1) * data["resolution"]
    assert np.sum(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1)) < raw_length


def test_soft_band_limits_distance_inside_an_unavoidable_costly_cell():
    data = scene()
    cells = route([(1, 1), (1, 2), (2, 2)])
    cost = np.zeros_like(data["ground"])
    cost[0, 2, 2] = 20.0
    points, owners = run(cells, {**data, "surface_cost": cost})
    assert np.any(cost[tuple(owners.T)] == 20.0)
    # A diagonal shortcut would travel sqrt(2) times farther in the goal cell.
    goal_cell = points[points[:, 0] >= 0.15 - 1.0e-9, :2]
    assert np.sum(np.linalg.norm(np.diff(goal_cell, axis=0), axis=1)) == pytest.approx(0.05)


def test_legal_corner_rounding_reduces_a_single_sharp_turn():
    data = scene()
    data["traversable"][:] = False
    data["traversable"][0, 1:4, 1:9] = True
    data["traversable"][0, 1:9, 6:9] = True
    cells = route([(2, 2), (2, 7), (7, 7)])
    points, _ = run(cells, data)
    turns = xy_turns(points)
    assert np.count_nonzero(turns > 0.1) >= 3
    assert np.max(turns) < 45.0
    blocked = np.argwhere(~data["traversable"][0])
    assert_avoids(points, blocked, data["resolution"])


@pytest.mark.parametrize("unknown", [False, True])
def test_neither_wall_nor_unknown_hole_is_crossed(unknown):
    data = scene()
    if unknown:
        data["ground"][0, 4, 4] = np.nan
    else:
        data["traversable"][0, 4, 4] = False
    cells = route([(2, 4), (2, 6), (6, 6), (6, 4)])
    points, _ = run(cells, data)
    assert_avoids(points, [(4, 4)], data["resolution"])


def test_supercover_does_not_use_an_unrelated_upper_floor_at_a_blocked_corner():
    data = scene(layers=2)
    data["ground"][1] = 1.2
    data["traversable"][0, 2, 1] = False
    cells = route([(1, 1), (1, 3), (3, 3)])
    points, owners = run(cells, data)
    assert np.all(owners[:, 0] == 0)
    assert_avoids(points, [(2, 1)], data["resolution"])


def test_observed_height_variation_is_followed_even_when_xy_is_straight():
    data = scene()
    data["ground"][0, 4, 2] = 0.15
    cells = route([(1, 2), (7, 2)])
    points, _ = run(cells, data)
    np.testing.assert_allclose(points[:, 1], 0.2, atol=1e-12)
    assert np.max(points[:, 2]) == pytest.approx(0.15)


def test_a_same_xy_floor_change_retains_its_actual_stair_connection():
    data = scene(layers=3)
    data["ground"][1] = 1.2
    data["ground"][2] = np.nan
    data["traversable"][2] = False
    perimeter = [
        (2, 2),
        (3, 2),
        (4, 2),
        (5, 2),
        (5, 3),
        (5, 4),
        (5, 5),
        (4, 5),
        (3, 5),
        (2, 5),
        (2, 4),
        (2, 3),
        (2, 2),
    ]
    cells = [(0, *perimeter[0])]
    for index, (x, y) in enumerate(perimeter[1:-1], start=1):
        data["ground"][2, x, y] = index * 0.1
        data["traversable"][2, x, y] = True
        cells.append((2, x, y))
    cells.append((1, *perimeter[-1]))
    points, _ = run(np.asarray(cells), data)
    assert np.linalg.norm(np.ptp(points[:, :2], axis=0)) > 0.15
    assert points[-1, 2] - points[0, 2] == pytest.approx(1.2)


def test_an_original_step_above_the_limit_is_rejected():
    data = scene()
    data["ground"][0, 3:, :] = 0.3
    cells = route([(1, 2), (6, 2)])
    with pytest.raises(ValueError, match="height step"):
        smooth_surface_path(points_for(cells, data), cells, **data)


def test_invalid_original_diagonal_is_not_published_as_safe():
    data = scene()
    data["traversable"][0, 2, 1] = False
    cells = np.asarray([(0, 1, 1), (0, 2, 2), (0, 3, 3)])
    with pytest.raises(ValueError, match="crosses blocked"):
        smooth_surface_path(points_for(cells, data), cells, **data)
