# The 2026-11-23 Go2 import pairs PCT CPU tomography with local PCD and NPZ handling.
# 2026-12-20: SpacemiT aligned this module with SDK Python conventions.
# 2026-12-21: SpacemiT corrected the modification date.
"""Registered PCD to safe NPZ through PCT's complete CPU tomography stages.

SPDX-License-Identifier: GPL-2.0-or-later
The scientific pipeline is PCT-SCAN-ROS2's CPU implementation of PCT CUDA
kernels, retained in _cpu_tomography.py. Input/output validation is local.
"""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy import ndimage

from ._cpu_tomography import cpu_point2map


def read_pcd(path):
    """Read standard little-endian ASCII/binary PCD XYZ, without Open3D."""
    path = Path(path).expanduser()
    with path.open("rb") as stream:
        header = {}
        for _ in range(128):
            line = stream.readline(8192)
            if not line:
                raise ValueError("PCD has no DATA header")
            try:
                fields = line.decode("ascii").strip().split()
            except UnicodeDecodeError as error:
                raise ValueError("PCD header is not ASCII") from error
            if not fields or fields[0].startswith("#"):
                continue
            key = fields[0].upper()
            header[key] = fields[1:]
            if key == "DATA":
                break
        else:
            raise ValueError("PCD header exceeds 128 lines")
        names = header.get("FIELDS", header.get("FIELD", []))
        if not all(axis in names for axis in ("x", "y", "z")) or len(set(names)) != len(names):
            raise ValueError("PCD requires unique x/y/z fields")
        try:
            sizes = [int(value) for value in header["SIZE"]]
            types = header["TYPE"]
            counts = [int(value) for value in header.get("COUNT", ["1"] * len(names))]
            points_count = (
                int(header["POINTS"][0])
                if "POINTS" in header
                else (int(header["WIDTH"][0]) * int(header.get("HEIGHT", ["1"])[0]))
            )
            encoding = header["DATA"][0].lower()
        except (KeyError, ValueError, IndexError) as error:
            raise ValueError("PCD metadata is incomplete") from error
        if (
            len(sizes) != len(names)
            or len(types) != len(names)
            or len(counts) != len(names)
            or min(counts) <= 0
            or points_count <= 0
        ):
            raise ValueError("PCD field sizes/counts or POINTS are invalid")
        scalar_types = {
            ("F", 4): "<f4",
            ("F", 8): "<f8",
            **{
                (kind, size): f"<{kind.lower()}{size}"
                for kind in ("I", "U")
                for size in (1, 2, 4, 8)
            },
        }
        dtype_fields = []
        for name, size, kind, count in zip(names, sizes, types, counts):
            if (kind.upper(), size) not in scalar_types:
                raise ValueError(f"Unsupported PCD field type {kind}/{size}")
            scalar = scalar_types[(kind.upper(), size)]
            dtype_fields.append((name, scalar) if count == 1 else (name, scalar, (count,)))
        if any(counts[names.index(axis)] != 1 for axis in ("x", "y", "z")):
            raise ValueError("PCD x/y/z must be scalar fields")
        if encoding == "ascii":
            values = np.loadtxt(stream, dtype=np.float64, ndmin=2)
            if values.shape != (points_count, sum(counts)):
                raise ValueError("PCD ASCII rows/columns do not match header")
            offsets = np.cumsum([0] + counts[:-1])
            points = values[:, [offsets[names.index(axis)] for axis in ("x", "y", "z")]]
        elif encoding == "binary":
            dtype = np.dtype(dtype_fields)
            expected = points_count * dtype.itemsize
            payload = stream.read(expected)
            if len(payload) != expected:
                raise ValueError("PCD binary payload is truncated")
            records = np.frombuffer(payload, dtype=dtype, count=points_count)
            points = np.column_stack([records[axis] for axis in ("x", "y", "z")])
        else:
            raise ValueError(
                "Only ASCII/binary PCD is supported; convert binary_compressed PCD first"
            )
    points = np.asarray(points, dtype=np.float32)
    points = points[np.all(np.isfinite(points), axis=1)]
    if not len(points):
        raise ValueError("PCD contains no finite XYZ points")
    return points


@dataclass(frozen=True)
class TomographyConfig:
    """PCT resolution, terrain thresholds and resource limits for CPU tomography."""

    resolution: float = 0.1
    ground_height: float = -0.2
    slice_height: float = 0.5
    kernel_size: int = 5
    interval_min: float = 0.5
    interval_free: float = 0.65
    slope_max: float = 0.4  # radians, matching PCT
    step_max: float = 0.2
    standable_ratio: float = 0.2
    cost_barrier: float = 50.0
    safe_margin: float = 0.4
    inflation: float = 0.2
    max_cells: int = 10_000_000

    def validate(self):
        """Raise ValueError for invalid dimensions, thresholds or filter settings."""
        positive = (
            self.resolution,
            self.slice_height,
            self.interval_min,
            self.interval_free,
            self.slope_max,
            self.step_max,
            self.cost_barrier,
        )
        if not np.all(np.isfinite(positive)) or min(positive) <= 0:
            raise ValueError("PCT metric/cost parameters must be positive and finite")
        if (
            not np.isfinite(self.ground_height)
            or not 0 < self.slope_max < np.pi / 2
            or self.interval_free < self.interval_min
            or not 0 < self.standable_ratio <= 1
            or self.kernel_size < 3
            or self.kernel_size % 2 != 1
            or self.max_cells <= 0
            or not np.isfinite(self.safe_margin)
            or self.safe_margin < 0
            or not np.isfinite(self.inflation)
            or self.inflation < 0
        ):
            raise ValueError("Invalid PCT ground/kernel/slope/headroom/inflation parameters")

    def upstream(self):
        """Return the nested configuration consumed by the PCT CPU kernels."""
        return SimpleNamespace(
            map=SimpleNamespace(
                resolution=self.resolution, ground_h=self.ground_height, slice_dh=self.slice_height
            ),
            trav=SimpleNamespace(
                **{
                    name: getattr(self, name)
                    for name in (
                        "kernel_size",
                        "interval_min",
                        "interval_free",
                        "slope_max",
                        "step_max",
                        "standable_ratio",
                        "cost_barrier",
                        "safe_margin",
                        "inflation",
                    )
                }
            ),
        )


def generate(points, config=None, frame_id="world"):
    """Return the same five PCT channels and metadata accepted by TomogramPlanner."""
    config = config or TomographyConfig()
    config.validate()
    points = np.asarray(points, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points):
        raise ValueError("Input must be a nonempty Nx3 registered point cloud")
    points = points[np.all(np.isfinite(points), axis=1)]
    if not len(points) or not frame_id:
        raise ValueError("Finite points and an explicit map frame are required")
    minimum, maximum = points.min(axis=0), points.max(axis=0)
    dim_x = int(np.ceil((maximum[0] - minimum[0]) / config.resolution)) + 4
    dim_y = int(np.ceil((maximum[1] - minimum[1]) / config.resolution)) + 4
    layers = max(1, int(np.ceil((maximum[2] - config.ground_height) / config.slice_height)))
    if dim_x * dim_y * layers > config.max_cells:
        raise ValueError("Initial tomography exceeds max_cells; increase resolution/slice_height")
    center = (maximum[:2] + minimum[:2]) / 2
    slice_h0 = config.ground_height + config.slice_height
    result = cpu_point2map(
        points, center, dim_x, dim_y, layers, slice_h0, config.upstream(), np, ndimage
    )
    channels = np.stack(result[:5]).astype(np.float32)
    return {
        "data": channels,
        "resolution": np.float64(config.resolution),
        "center": center,
        "slice_h0": np.float64(slice_h0),
        "slice_dh": np.float64(config.slice_height),
        "frame_id": np.array(frame_id),
    }


def main():
    """Read a registered PCD and write the requested PCT map archive."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input", type=Path, required=True, help="registered ASCII/binary PCD with observed ground"
    )
    parser.add_argument("--output", type=Path, required=True, help="safe .npz tomogram")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--force", action="store_true")
    defaults = TomographyConfig()
    for name in defaults.__dataclass_fields__:
        value = getattr(defaults, name)
        parser.add_argument("--" + name.replace("_", "-"), type=type(value), default=value)
    args = parser.parse_args()
    try:
        target = args.output.expanduser()
        if target.suffix.lower() != ".npz":
            raise ValueError("Output must end in .npz")
        if target.exists() and not args.force:
            raise ValueError("Output already exists; pass --force to replace it")
        config = TomographyConfig(
            **{name: getattr(args, name) for name in defaults.__dataclass_fields__}
        )
        points = read_pcd(args.input)
        payload = generate(points, config, args.frame_id)
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("wb") as stream:
            np.savez_compressed(stream, **payload)
        valid = np.isfinite(payload["data"][3])
        print(
            json.dumps(
                {
                    "state": "success",
                    "backend": "PCT CPU tomography",
                    "points": len(points),
                    "shape": list(payload["data"].shape),
                    "valid_ground": int(valid.sum()),
                    "output": str(target),
                }
            )
        )
        return 0
    except (ValueError, OSError) as error:
        print(json.dumps({"state": "failed", "detail": str(error)}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
