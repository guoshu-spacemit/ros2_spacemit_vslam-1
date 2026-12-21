# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-11-30: Limit soft traversal costs when smoothing routes in the Go2 planner.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Visibility simplification and checked XY corner rounding on observed ground.

The supplied mask defines obstacles. Every output sample keeps an actual ground
height and a matching [layer, x, y] cell. Published segments use closed-cell
supercover checks, including exact corner contacts. A supplied soft cost limits
how much travel is allowed on costly ground during smoothing.
"""

import itertools

import numpy as np


_EPS = 1e-9


def _cover(point):
    axes = []
    for value in point:
        value = float(value) + 0.5
        boundary = round(value)
        axes.append(
            (boundary - 1, boundary) if abs(value - boundary) < _EPS else (int(np.floor(value)),)
        )
    return itertools.product(*axes)


def _parameters(a, b):
    """Sub-cell samples plus all grid crossings and crossed-cell interiors."""
    delta = b - a
    crossings = [0.0, 1.0]
    for axis in range(2):
        if abs(delta[axis]) < _EPS:
            continue
        lower, upper = sorted((a[axis], b[axis]))
        for index in range(int(np.floor(lower - 0.5)), int(np.ceil(upper + 0.5)) + 1):
            t = (index + 0.5 - a[axis]) / delta[axis]
            if _EPS < t < 1.0 - _EPS:
                crossings.append(float(t))
    crossings = sorted(crossings)
    samples = list(np.linspace(0.0, 1.0, max(2, int(np.ceil(np.linalg.norm(delta) * 4)) + 1)))
    samples += crossings
    samples += [(left + right) * 0.5 for left, right in zip(crossings[:-1], crossings[1:])]
    result = []
    for t in sorted(samples):
        if not result or t - result[-1] > _EPS:
            result.append(t)
    return result


def smooth_surface_path(
    points, cells, *, ground, traversable, resolution, max_step_height, surface_cost=None
):
    """Return matching sampled points/cells with fixed original endpoints.

    Farthest-visible shortcuts remove unnecessary grid bends. At each remaining
    XY corner, a short quadratic Bezier replaces the vertex only if its sampled
    polyline passes the same full surface checks. A failed rounding attempt
    leaves that safe corner unchanged. XY is rounded; real terrain-height steps
    remain and no dynamics or continuous 3D curvature guarantee is made.

    With a nonnegative per-layer surface cost, smoothing can reuse the raw
    route's costly cells without increasing the total cost-weighted XY travel.
    """
    points = np.asarray(points, dtype=np.float64)
    given_cells = np.asarray(cells)
    ground = np.asarray(ground, dtype=np.float64)
    traversable = np.asarray(traversable, dtype=bool)
    if (
        points.ndim != 2
        or points.shape[1] != 3
        or given_cells.shape != points.shape
        or not np.all(np.isfinite(points))
        or not np.all(np.isfinite(given_cells))
        or not np.all(given_cells == np.rint(given_cells))
    ):
        raise ValueError("Smoothing needs matching finite Nx3 points and integer cells")
    cells = given_cells.astype(np.int64)
    if (
        ground.ndim != 3
        or min(ground.shape) < 1
        or traversable.shape != ground.shape
        or not np.isfinite(resolution)
        or resolution <= 0
        or not np.isfinite(max_step_height)
        or max_step_height <= 0
    ):
        raise ValueError("Invalid smoothing ground, mask, resolution or step limit")
    if not len(points):
        return points.copy(), cells.copy()
    if np.any(cells < 0) or np.any(cells >= np.array(ground.shape)):
        raise ValueError("Smoothing route cell is outside the map")
    valid = traversable & np.isfinite(ground)
    if (
        not np.all(valid[tuple(cells.T)])
        or not np.allclose(points[:, 2], ground[tuple(cells.T)], atol=1e-6, rtol=0.0)
        or np.any(np.abs(np.diff(points[:, 2])) > max_step_height + _EPS)
    ):
        raise ValueError("Original route contains invalid support or an excessive height step")
    if len(points) == 1:
        return points.copy(), cells.copy()
    origin = points[0, :2] - cells[0, 1:] * resolution
    smoothing_support = valid
    raw_cost = None
    if surface_cost is not None:
        surface_cost = np.asarray(surface_cost, dtype=np.float64)
        if surface_cost.shape != ground.shape:
            raise ValueError("Invalid smoothing surface cost shape")
        observed_cost = surface_cost[valid]
        if not np.all(np.isfinite(observed_cost)) or np.any(observed_cost < 0):
            raise ValueError("Smoothing surface cost must be finite and nonnegative")
        if np.any(observed_cost > 0):
            smoothing_support = valid & (surface_cost == 0)
            smoothing_support[tuple(cells.T)] = True
            # Each native grid edge spends half its XY length in each endpoint cell.
            edge_length = np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1)
            costs = surface_cost[tuple(cells.T)]
            raw_cost = np.r_[0.0, np.cumsum((costs[:-1] + costs[1:]) * 0.5 * edge_length)]

    def trace(vertices, first_cell, last_cell, support):
        sampled = []
        for number, (start, end) in enumerate(zip(vertices[:-1], vertices[1:])):
            a, b = (start[:2] - origin) / resolution, (end[:2] - origin) / resolution
            if np.linalg.norm(b - a) < _EPS and abs(end[2] - start[2]) > _EPS:
                return None  # A same-XY floor change needs its real connecting route.
            sampled.extend(start + t * (end - start) for t in _parameters(a, b)[int(number > 0) :])
        output, owners = [], []
        previous_height, previous_layer = None, None
        for number, reference in enumerate(sampled):
            xy = (reference[:2] - origin) / resolution
            x, y = np.floor(xy + 0.5 + _EPS).astype(int)
            if not (0 <= x < ground.shape[1] and 0 <= y < ground.shape[2]):
                return None
            heights = ground[:, x, y]
            eligible = support[:, x, y] & (np.abs(heights - reference[2]) <= max_step_height + _EPS)
            if previous_height is not None:
                eligible &= np.abs(heights - previous_height) <= max_step_height + _EPS
            layers = np.flatnonzero(eligible)
            forced = first_cell if number == 0 else None
            if number == len(sampled) - 1:
                forced = last_cell
            if forced is not None:
                if (x, y) != tuple(forced[1:]):
                    return None
                layers = layers[layers == forced[0]]
            if not len(layers):
                return None
            layer = min(
                layers,
                key=lambda item: (
                    abs(heights[item] - reference[2]),
                    item != previous_layer,
                    int(item),
                ),
            )
            height = heights[layer]
            for cx, cy in _cover(xy):
                if not (0 <= cx < ground.shape[1] and 0 <= cy < ground.shape[2]):
                    return None
                covered = valid[:, cx, cy] & (
                    np.abs(ground[:, cx, cy] - height) <= max_step_height + _EPS
                )
                if previous_height is not None:
                    covered &= np.abs(ground[:, cx, cy] - previous_height) <= max_step_height + _EPS
                if not np.any(covered):
                    return None
            point = np.array([reference[0], reference[1], height])
            if not output or not np.allclose(point, output[-1], atol=1e-12, rtol=0.0):
                output.append(point)
                owners.append((layer, x, y))
            previous_height, previous_layer = height, layer
        if not output:
            return None
        output[0], output[-1] = vertices[0].copy(), vertices[-1].copy()
        owners[0], owners[-1] = tuple(first_cell), tuple(last_cell)
        return np.asarray(output), np.asarray(owners, dtype=np.int64)

    def has_possible_shortcut(start, end):
        if raw_cost is None:
            return True
        # Reject blocked candidates in bulk before tracing all grid crossings.
        length = np.linalg.norm(end[:2] - start[:2]) / resolution
        fractions = np.linspace(0.0, 1.0, max(2, int(np.ceil(length * 4)) + 1))
        samples = start + fractions[:, None] * (end - start)
        xy = (samples[:, :2] - origin) / resolution
        grid_x, grid_y = np.floor(xy + 0.5 + _EPS).astype(int).T
        if (
            np.any(grid_x < 0)
            or np.any(grid_x >= ground.shape[1])
            or np.any(grid_y < 0)
            or np.any(grid_y >= ground.shape[2])
        ):
            return False
        compatible = smoothing_support[:, grid_x, grid_y] & (
            np.abs(ground[:, grid_x, grid_y] - samples[:, 2]) <= max_step_height + _EPS
        )
        return np.all(np.any(compatible, axis=0))

    def keeps_soft_cost(result, first, last):
        if result is None:
            return False
        if raw_cost is None or raw_cost[-1] == 0:
            return True
        samples, owners = result
        costs = surface_cost[tuple(owners.T)]
        if not np.any(costs):
            return True
        xy = samples[:, :2]
        midpoint = (xy[:-1] + xy[1:]) * 0.5
        midpoint_cells = np.floor((midpoint - origin) / resolution + 0.5 + _EPS)
        # Trace already samples grid crossings, so the midpoint selects the
        # cell for each interval. Use the higher cost for an in-cell layer change.
        left_cost = np.where(np.all(midpoint_cells == owners[:-1, 1:], axis=1), costs[:-1], 0)
        right_cost = np.where(np.all(midpoint_cells == owners[1:, 1:], axis=1), costs[1:], 0)
        lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        return np.dot(np.maximum(left_cost, right_cost), lengths) <= (
            raw_cost[last] - raw_cost[first] + _EPS
        )

    baseline = trace(points, cells[0], cells[-1], valid)
    if baseline is None:
        raise ValueError("Original route crosses blocked, unknown or incompatible support")
    retained = [0]
    while retained[-1] < len(points) - 1:
        first, last = retained[-1], len(points) - 1
        while last > first + 1:
            if has_possible_shortcut(points[first], points[last]):
                shortcut = trace(
                    points[[first, last]], cells[first], cells[last], smoothing_support
                )
                if keeps_soft_cost(shortcut, first, last):
                    break
            last -= 1
        retained.append(last)
    vertices = points[retained]
    rounded = [vertices[0]]
    for number in range(1, len(vertices) - 1):
        before, corner, after = vertices[number - 1 : number + 2]
        incoming, outgoing = corner[:2] - before[:2], after[:2] - corner[:2]
        left, right = np.linalg.norm(incoming), np.linalg.norm(outgoing)
        accepted = False
        if min(left, right) > _EPS:
            cosine = np.dot(incoming, outgoing) / (left * right)
            if -0.99 < cosine < 0.999:
                for scale in (1.0, 0.5, 0.25):
                    radius = min(2.0 * resolution, 0.25 * min(left, right)) * scale
                    entry = corner + (before - corner) * (radius / left)
                    exit_point = corner + (after - corner) * (radius / right)
                    t = np.linspace(0.0, 1.0, 9)[:, None]
                    curve = (
                        (1.0 - t) ** 2 * entry + 2.0 * t * (1.0 - t) * corner + t**2 * exit_point
                    )
                    if raw_cost is None:
                        candidate = np.vstack((rounded, curve, vertices[number + 1 :]))
                        first, last = 0, len(points) - 1
                    else:
                        # Check the changed corner first. The final trace will
                        # check combined corners and their full cost together.
                        candidate = np.vstack((before, curve, after))
                        first, last = retained[number - 1], retained[number + 1]
                    corner_route = trace(candidate, cells[first], cells[last], smoothing_support)
                    if keeps_soft_cost(corner_route, first, last):
                        rounded.extend(curve)
                        accepted = True
                        break
        if not accepted:
            rounded.append(corner)
    rounded.append(vertices[-1])
    result = trace(np.asarray(rounded), cells[0], cells[-1], smoothing_support)
    if keeps_soft_cost(result, 0, len(points) - 1):
        return result
    if raw_cost is None:
        return baseline
    simpler = trace(vertices, cells[0], cells[-1], smoothing_support)
    if keeps_soft_cost(simpler, 0, len(points) - 1):
        return simpler
    return points.copy(), cells.copy()
