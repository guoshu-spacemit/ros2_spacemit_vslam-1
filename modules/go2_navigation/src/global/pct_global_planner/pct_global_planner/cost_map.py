# 2026-11-30: Added shared obstacle and soft traversal costs for the Go2 planner.
# 2026-12-01: Added bounded, distance-based decay of obstacle penalties.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Build binary PCT traversal costs with optional obstacle inflation.

SPDX-License-Identifier: GPL-2.0-or-later
"""

import numpy as np
from scipy.ndimage import distance_transform_edt


def _propagate_inflation_to_aliases(costs, traversable, ground):
    """Assign the same penalty to aliases of the same physical XYZ point."""
    inflated_columns = np.any(traversable & (costs > 0.0), axis=0)
    layers, grid_x, grid_y = np.nonzero(traversable & inflated_columns)
    if not len(layers):
        return
    height = ground[layers, grid_x, grid_y]
    ordered = np.lexsort((height, grid_y, grid_x))
    cells = (layers[ordered], grid_x[ordered], grid_y[ordered])
    sorted_x, sorted_y, sorted_height = cells[1], cells[2], height[ordered]
    new_group = (
        (sorted_x[1:] != sorted_x[:-1])
        | (sorted_y[1:] != sorted_y[:-1])
        | (sorted_height[1:] != sorted_height[:-1])
    )
    group_start = np.r_[0, np.flatnonzero(new_group) + 1]
    max_cost = np.maximum.reduceat(costs[cells], group_start)
    costs[cells] = np.repeat(max_cost, np.diff(np.r_[group_start, len(ordered)]))


def _graded_inflation(distance, resolution, radius_m, decay_length_m):
    """Normalize the exponential to one at the first cell and zero at the radius."""
    with np.errstate(over="ignore"):
        total_drop = -np.expm1(-(radius_m - resolution) / decay_length_m)
        if total_drop == 0.0:
            # The decay length exceeds the representable range for this scale.
            return (radius_m - distance) / (radius_m - resolution)
        inner = np.exp(-np.maximum(distance - resolution, 0.0) / decay_length_m)
        outer = -np.expm1(-(radius_m - distance) / decay_length_m)
        return np.clip(inner * outer / total_drop, 0.0, 1.0)


def build_binary_cost_map(
    raw_cost,
    ground,
    resolution,
    *,
    obstacle_cost=50.0,
    obstacle_inflation_radius_m=0.0,
    obstacle_inflation_cost=20.0,
    obstacle_inflation_decay_length_m=0.0,
):
    """Classify layer/x/y arrays as free, soft inflation, or hard blocked.

    Only explicitly stored hard cells seed the horizontal metric inflation.
    Unobserved or invalid cells stay blocked. A positive decay length selects a
    truncated exponential, and zero selects a constant penalty within the radius.
    """
    raw_cost, ground = np.asarray(raw_cost), np.asarray(ground)
    if raw_cost.ndim != 3 or ground.shape != raw_cost.shape or min(raw_cost.shape) <= 0:
        raise ValueError("Cost and ground arrays must share a nonempty (layers, x, y) shape")
    if not np.isfinite(resolution) or resolution <= 0:
        raise ValueError("Map resolution must be finite and positive")
    obstacle_cost = float(obstacle_cost)
    if not np.isfinite(obstacle_cost) or obstacle_cost <= 0:
        raise ValueError("obstacle_cost must be finite and positive")
    if not np.isfinite(obstacle_inflation_radius_m) or obstacle_inflation_radius_m < 0:
        raise ValueError("obstacle_inflation_radius_m must be finite and nonnegative")
    decay_length_m = float(obstacle_inflation_decay_length_m)
    if not np.isfinite(decay_length_m) or decay_length_m < 0:
        raise ValueError("obstacle_inflation_decay_length_m must be finite and nonnegative")
    valid_cost = np.isfinite(raw_cost) & (raw_cost >= 0)
    traversable = np.isfinite(ground) & valid_cost & (raw_cost < obstacle_cost)
    costs = np.where(traversable, 0.0, obstacle_cost)
    if obstacle_inflation_radius_m == 0:
        return costs
    if not np.isfinite(obstacle_inflation_cost) or not 0 < obstacle_inflation_cost < obstacle_cost:
        raise ValueError("obstacle_inflation_cost must be positive and below obstacle_cost")
    hard_obstacles = valid_cost & (raw_cost >= obstacle_cost)
    radius_m = float(obstacle_inflation_radius_m)
    if decay_length_m > 0 and radius_m <= resolution:
        return costs
    # The constant band includes cells exactly at the configured metric radius.
    with np.errstate(over="ignore"):
        inclusive_radius_m = np.nextafter(radius_m, np.inf)
    for layer, obstacles in enumerate(hard_obstacles):
        if np.any(obstacles):
            distance = distance_transform_edt(~obstacles, sampling=resolution)
            if decay_length_m == 0:
                band = traversable[layer] & (distance <= inclusive_radius_m)
                costs[layer, band] = obstacle_inflation_cost
            else:
                band = traversable[layer] & (distance < radius_m)
                costs[layer, band] = obstacle_inflation_cost * _graded_inflation(
                    distance[band], resolution, radius_m, decay_length_m
                )
    if len(costs) > 1:
        _propagate_inflation_to_aliases(costs, traversable, ground)
    return costs
