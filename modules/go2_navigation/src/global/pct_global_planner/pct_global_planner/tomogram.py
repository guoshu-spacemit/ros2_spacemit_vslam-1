# The 2026-11-23 Go2 import adapts PCT's layer layout, gateways and coordinates.
# 2026-11-30: Added soft costs and selection of reachable map elevations.
# 2026-12-01: Applied distance-based obstacle costs in native route searches.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Validated PCT tomograms and original C++ multilayer A* routes.

SPDX-License-Identifier: GPL-2.0-or-later
Tomogram layout and gateway rules derive from PCT-SCAN-ROS2 at the revision
recorded in NOTICE. Pickle input is for trusted upstream/local assets only.
NPZ inputs never enable NumPy pickle deserialization.
"""

from dataclasses import dataclass
from pathlib import Path
import logging
import pickle

import numpy as np
from scipy.ndimage import distance_transform_edt

from . import _native
from .cost_map import build_binary_cost_map


# The legacy native A* cost mode ignores step penalties below this threshold.
MIN_NATIVE_STEP_PENALTY = 5.0


class PlanningError(ValueError):
    """Invalid map, endpoint, or unavailable native route."""


@dataclass(frozen=True)
class Route:
    """A ground route in world coordinates and the corresponding PCT layer cells."""

    points: np.ndarray
    cells: np.ndarray  # [layer, grid_x, grid_y], including the start cell
    snapped_start: np.ndarray
    snapped_goal: np.ndarray
    raw_points: np.ndarray = None
    raw_cells: np.ndarray = None

    @property
    def length(self):
        """Return the total three-dimensional path length in metres."""
        return float(np.linalg.norm(np.diff(self.points, axis=0), axis=1).sum())

    @property
    def layers(self):
        """Return the sorted indices of all traversed map layers."""
        return sorted(int(layer) for layer in np.unique(self.cells[:, 0]))

    @property
    def height_gain(self):
        """Return the difference between the highest and lowest elevations in metres."""
        return float(np.ptp(self.points[:, 2]))


def load_tomogram(path, frame_id="world"):
    """Read data=(5,layers,x,y), resolution, center, slice_h0, slice_dh."""
    path = Path(path).expanduser()
    if not path.is_file():
        raise PlanningError(f"Tomogram file does not exist: {path}")
    try:
        if path.suffix.lower() == ".npz":
            with np.load(path, allow_pickle=False) as archive:
                payload = {key: archive[key] for key in archive.files}
        elif path.suffix.lower() in (".pickle", ".pkl"):
            with path.open("rb") as stream:
                payload = pickle.load(stream)
        else:
            raise PlanningError("Tomogram must be a safe .npz or trusted .pickle/.pkl")
    except PlanningError:
        raise
    except Exception as error:
        raise PlanningError(f"Cannot read tomogram: {error}") from error
    required = {"data", "resolution", "center", "slice_h0", "slice_dh"}
    if not isinstance(payload, dict) or required.difference(payload):
        raise PlanningError(f"Tomogram requires fields: {sorted(required)}")
    try:
        data = np.asarray(payload["data"], dtype=np.float64)
        resolution = float(np.asarray(payload["resolution"]).item())
        center = np.asarray(payload["center"], dtype=np.float64)
        slice_h0 = float(np.asarray(payload["slice_h0"]).item())
        slice_dh = float(np.asarray(payload["slice_dh"]).item())
    except (TypeError, ValueError) as error:
        raise PlanningError(f"Invalid numeric tomogram metadata: {error}") from error
    if data.ndim != 4 or data.shape[0] != 5 or min(data.shape[1:]) <= 0:
        raise PlanningError(f"Expected tomogram shape (5,layers,x,y), got {data.shape}")
    if np.prod(data.shape[1:]) > 10_000_000:
        raise PlanningError("Tomogram exceeds 10 million cells")
    if center.shape != (2,) or not np.all(np.isfinite(center)):
        raise PlanningError("Tomogram center must contain two finite XY coordinates")
    if (
        not np.isfinite(resolution)
        or resolution <= 0
        or not np.isfinite(slice_dh)
        or slice_dh <= 0
        or not np.isfinite(slice_h0)
    ):
        raise PlanningError("Tomogram resolution/slice_dh must be positive and metadata finite")
    if "frame_id" in payload and str(np.asarray(payload["frame_id"]).item()) != frame_id:
        raise PlanningError(f"Tomogram frame does not match {frame_id}")
    return data, resolution, center, slice_h0, slice_dh


class TomogramPlanner:
    """PCT A* over elevation layers; no flat-grid fallback or GPMP optimizer."""

    def __init__(
        self,
        tomogram_file,
        *,
        frame_id="world",
        cost_threshold=20.0,
        step_cost_weight=1.0,
        clearance_enabled=True,
        preferred_clearance=0.5,
        clearance_cost=20.0,
        snap_radius=0.6,
        snap_height_tolerance=1.0,
        surface_adjacency=False,
        max_step_height=0.3,
        binary_traversability=False,
        obstacle_cost=50.0,
        smooth_path=False,
        obstacle_inflation_radius_m=0.0,
        obstacle_inflation_cost=20.0,
        obstacle_inflation_decay_length_m=0.0,
    ):
        values = (
            cost_threshold,
            step_cost_weight,
            preferred_clearance,
            clearance_cost,
            snap_radius,
            snap_height_tolerance,
            obstacle_inflation_radius_m,
        )
        if not np.all(np.isfinite(values)) or min(values) < 0 or preferred_clearance <= 0:
            raise PlanningError("PCT costs and endpoint limits must be finite and nonnegative")
        if not np.isfinite(max_step_height) or max_step_height <= 0:
            raise PlanningError("max_step_height must be finite and positive")
        if not np.isfinite(obstacle_cost) or obstacle_cost <= 0:
            raise PlanningError("obstacle_cost must be finite and positive")
        if (
            not np.isfinite(obstacle_inflation_decay_length_m)
            or obstacle_inflation_decay_length_m < 0
        ):
            raise PlanningError("obstacle_inflation_decay_length_m must be finite and nonnegative")
        self.binary_traversability = bool(binary_traversability)
        self.smooth_path = bool(smooth_path)
        self.surface_adjacency = bool(surface_adjacency)
        self.obstacle_inflation_enabled = obstacle_inflation_radius_m > 0
        graded_inflation = self.obstacle_inflation_enabled and obstacle_inflation_decay_length_m > 0
        if self.binary_traversability and not self.surface_adjacency:
            raise PlanningError("Binary routing requires surface_adjacency=true")
        if self.smooth_path and not self.binary_traversability:
            raise PlanningError("Path smoothing requires binary_traversability=true")
        if self.obstacle_inflation_enabled:
            if not self.binary_traversability:
                raise PlanningError("Obstacle inflation requires binary_traversability=true")
            penalty = float(step_cost_weight) * float(obstacle_inflation_cost)
            if graded_inflation and not 0 < penalty < np.inf:
                raise PlanningError(
                    "Inflation cost times step_cost_weight must be positive and finite"
                )
            if not graded_inflation and not MIN_NATIVE_STEP_PENALTY <= penalty < np.inf:
                raise PlanningError(
                    f"Inflation cost times step_cost_weight must be at least "
                    f"{MIN_NATIVE_STEP_PENALTY:g} and finite for native A*"
                )
        self.obstacle_cost = float(obstacle_cost)
        self.max_step_height = float(max_step_height)
        self.cost_threshold = 0.0 if self.binary_traversability else float(cost_threshold)
        if self.obstacle_inflation_enabled:
            self.cost_threshold = float(obstacle_inflation_cost)
        self.snap_radius = float(snap_radius)
        self.snap_height_tolerance = float(snap_height_tolerance)
        data, self.resolution, self.center, self.slice_h0, self.slice_dh = load_tomogram(
            tomogram_file, frame_id
        )
        self.n_layers, self.dim_x, self.dim_y = data.shape[1:]
        self.offset = np.array([self.dim_x // 2, self.dim_y // 2])
        self.raw_cost = data[0].copy()
        self.ground = data[3].copy()
        self.valid_ground = np.isfinite(self.ground)
        if self.binary_traversability:
            try:
                search_cost = build_binary_cost_map(
                    self.raw_cost,
                    self.ground,
                    self.resolution,
                    obstacle_cost=self.obstacle_cost,
                    obstacle_inflation_radius_m=obstacle_inflation_radius_m,
                    obstacle_inflation_cost=obstacle_inflation_cost,
                    obstacle_inflation_decay_length_m=obstacle_inflation_decay_length_m,
                )
            except ValueError as error:
                raise PlanningError(str(error)) from error
            self.traversable = search_cost < self.obstacle_cost
        else:
            valid_cost = self.valid_ground & np.isfinite(self.raw_cost) & (self.raw_cost >= 0)
            self.traversable = valid_cost & (self.raw_cost <= self.cost_threshold)
            # Keep unknown ground and invalid cost blocked at the native boundary.
            with np.errstate(over="ignore", invalid="ignore"):
                blocked_cost = max(1e6, float(np.nextafter(self.cost_threshold, np.inf)))
            if not np.isfinite(blocked_cost):
                raise PlanningError("PCT cost threshold leaves no finite blocked-cell cost")
            search_cost = np.where(valid_cost, self.raw_cost, blocked_cost)
        if not np.any(self.traversable):
            raise PlanningError("Tomogram contains no traversable ground cells")
        self.gateway = np.zeros_like(self.raw_cost)
        if not self.binary_traversability:
            valid_pair = (
                self.valid_ground[1:]
                & self.valid_ground[:-1]
                & np.isfinite(self.raw_cost[1:])
                & np.isfinite(self.raw_cost[:-1])
                & (self.raw_cost[1:] >= 0)
                & (self.raw_cost[:-1] >= 0)
            )
            cost_delta = self.raw_cost[1:] - self.raw_cost[:-1]
            height_delta = np.abs(self.ground[1:] - self.ground[:-1])
            self.gateway[:-1][(cost_delta < -8.0) & (height_delta < 0.1) & valid_pair] = 2
            self.gateway[1:][(cost_delta > 8.0) & (height_delta < 0.1) & valid_pair] = -2

        self.clearance = np.zeros_like(search_cost)
        if not self.binary_traversability and clearance_enabled:
            for layer in range(self.n_layers):
                padded = np.pad(self.traversable[layer], 1, constant_values=False)
                self.clearance[layer] = distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution
            soft = clearance_cost * np.clip(1 - self.clearance / preferred_clearance, 0, 1)
            search_cost[self.traversable] = np.maximum(
                search_cost[self.traversable], np.minimum(soft[self.traversable], cost_threshold)
            )
        self.search_cost = search_cost
        height = np.where(self.valid_ground, self.ground, 0.0)
        # PCT quantizes height into an integer voxel index.
        if np.any(np.abs(height / self.resolution) > 1e8):
            raise PlanningError("Tomogram ground height exceeds native coordinate range")
        ceiling = np.nan_to_num(data[4], nan=1e6, posinf=1e6, neginf=-1e6)
        gx = np.nan_to_num(data[1], nan=0.0, posinf=0.0, neginf=0.0)
        gy = np.nan_to_num(data[2], nan=0.0, posinf=0.0, neginf=0.0)

        def flatten(array):
            return np.ascontiguousarray(array.reshape(-1, self.dim_y), dtype=np.float64)

        if self.binary_traversability and not self.obstacle_inflation_enabled:
            step_cost_weight = 0.0
        self.native = _native.Astar()
        native_options = {"use_legacy_step_cost_floor": False} if graded_inflation else {}
        self.native.init(
            self.cost_threshold,
            self.n_layers,
            self.resolution,
            step_cost_weight,
            flatten(search_cost),
            flatten(height),
            flatten(self.gateway),
            **native_options,
        )
        self.native.set_surface_adjacency(self.surface_adjacency, max_step_height)
        self.elevation_map = _native.DenseElevationMap()
        self.elevation_map.init(
            self.resolution,
            self.n_layers,
            flatten(search_cost),
            flatten(self.gateway),
            flatten(height),
            flatten(ceiling),
            flatten(gy),
            flatten(-gx),
        )

    def grid_to_world(self, layer, grid_x, grid_y):
        """Convert a layer and two grid indices to world XYZ coordinates in metres."""
        xy = (np.array([grid_x, grid_y]) - self.offset) * self.resolution + self.center
        # Native map coordinates are (column=grid_y,row=grid_x).
        height = self.elevation_map.get_height(int(layer), float(grid_y), float(grid_x))
        return np.array([xy[0], xy[1], height], dtype=np.float64)

    def _nearby_ground(self, position_xy):
        index = np.rint((position_xy - self.center) / self.resolution) + self.offset
        if not (0 <= index[0] < self.dim_x and 0 <= index[1] < self.dim_y):
            raise PlanningError("Endpoint lies outside the tomogram")
        index = index.astype(np.int64)
        radius_cells = int(np.ceil(self.snap_radius / self.resolution))
        xmin, ymin = np.maximum(index - radius_cells, 0)
        xmax, ymax = np.minimum(index + radius_cells + 1, [self.dim_x, self.dim_y])
        candidates = np.argwhere(self.traversable[:, xmin:xmax, ymin:ymax])
        if not len(candidates):
            raise PlanningError("No traversable ground near endpoint")
        candidates[:, 1] += xmin
        candidates[:, 2] += ymin
        xy = (candidates[:, 1:] - self.offset) * self.resolution + self.center
        horizontal = np.linalg.norm(xy - position_xy, axis=1)
        return candidates, horizontal

    def snap(self, pose):
        """Return the closest traversable cell and world XYZ for a finite XYZ pose.

        Raise PlanningError if the pose exceeds the configured distance or height limits."""
        pose = np.asarray(pose, dtype=np.float64)
        if pose.shape != (3,) or not np.all(np.isfinite(pose)):
            raise PlanningError("Endpoint must contain finite XYZ coordinates")
        candidates, horizontal = self._nearby_ground(pose[:2])
        heights = self.ground[candidates[:, 0], candidates[:, 1], candidates[:, 2]]
        vertical = np.abs(heights - pose[2])
        allowed = (horizontal <= self.snap_radius + 1e-8) & (
            vertical <= self.snap_height_tolerance + 1e-8
        )
        if not np.any(allowed):
            raise PlanningError("Endpoint exceeds horizontal/height snapping limits")
        distances = np.hypot(horizontal, vertical)
        distances[~allowed] = np.inf
        cell = candidates[np.argmin(distances)].astype(np.int32)
        point = self.grid_to_world(*cell)
        return cell, point

    def _snap_map_goal(self, goal, native_start, start_height):
        if not self.surface_adjacency:
            raise PlanningError("Map-derived goal height requires surface_adjacency=true")
        goal = np.asarray(goal, dtype=np.float64)
        if goal.shape not in ((2,), (3,)) or not np.all(np.isfinite(goal[:2])):
            raise PlanningError("Map-derived goal must contain finite XY coordinates")
        candidates, horizontal = self._nearby_ground(goal[:2])
        within_radius = horizontal <= self.snap_radius + 1e-8
        candidates = candidates[within_radius]
        if not len(candidates):
            raise PlanningError("No traversable ground within goal snap radius")
        heights = self.ground[candidates[:, 0], candidates[:, 1], candidates[:, 2]]
        # Stacked surfaces at the same XY prefer the snapped start's actual elevation.
        order = np.lexsort((np.abs(heights - start_height), horizontal[within_radius]))
        candidates = candidates[order].astype(np.int32)
        native_goals = candidates[:, [0, 2, 1]]
        selected = self.native.find_reachable_surface_goal(native_start, native_goals)
        if selected < 0:
            raise PlanningError("No reachable ground within goal snap radius")
        cell = candidates[selected]
        return cell, self.grid_to_world(*cell)

    def plan(self, start, goal, *, goal_from_map=False):
        """Plan between map XYZ endpoints, or derive goal Z from reachable ground near XY."""
        start_cell, start_point = self.snap(start)
        # Original PCT Search input [layer,column,row], output [layer,row,column].
        native_start = start_cell[[0, 2, 1]].astype(np.int32)
        if goal_from_map:
            goal_cell, goal_point = self._snap_map_goal(goal, native_start, start_point[2])
        else:
            goal_cell, goal_point = self.snap(goal)
        if np.array_equal(start_cell, goal_cell):
            raise PlanningError("Start and goal snap to the same ground cell")
        native_goal = goal_cell[[0, 2, 1]].astype(np.int32)
        if not self.native.search(native_start, native_goal):
            raise PlanningError("PCT native multilayer A* found no route")
        cells = np.rint(self.native.get_result_matrix()).astype(np.int32)
        if cells.ndim != 2 or cells.shape[1] != 3 or not len(cells):
            raise PlanningError("PCT native search returned an empty route")
        cells = np.vstack((start_cell, cells))
        if (
            np.any(cells[:, 0] < 0)
            or np.any(cells[:, 0] >= self.n_layers)
            or np.any(cells[:, 1] < 0)
            or np.any(cells[:, 1] >= self.dim_x)
            or np.any(cells[:, 2] < 0)
            or np.any(cells[:, 2] >= self.dim_y)
            or not np.all(self.valid_ground[cells[:, 0], cells[:, 1], cells[:, 2]])
        ):
            raise PlanningError("PCT route contains invalid ground cells")
        # Gateway cells may exceed the threshold; native PCT permits them only
        # when the elevation is continuous. Do not flatten or discard gateways.
        points = np.vstack([self.grid_to_world(*cell) for cell in cells])
        if np.linalg.norm(points[-1] - goal_point) > self.resolution * 0.01:
            raise PlanningError("PCT route did not reach the snapped goal")
        if self.smooth_path:
            from ._path_smoothing import smooth_surface_path

            try:
                smoothed, smooth_cells = smooth_surface_path(
                    points,
                    cells,
                    ground=self.ground,
                    traversable=self.traversable,
                    resolution=self.resolution,
                    max_step_height=self.max_step_height,
                    surface_cost=self.search_cost if self.obstacle_inflation_enabled else None,
                )
            except ValueError as error:
                logging.getLogger(__name__).warning(
                    "Path smoothing skipped; retaining original PCT route: %s", error
                )
                smoothed, smooth_cells = points, cells
            return Route(
                smoothed, smooth_cells, start_point, goal_point, raw_points=points, raw_cells=cells
            )
        return Route(points, cells, start_point, goal_point)
