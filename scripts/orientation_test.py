#!/usr/bin/env python3
"""Brute-force helper for tuning WTStance orientation mapping.

This script compares the device's reported orientation triplet against the
measured acceleration vector (which should align with gravity when the unit is
static).  It enumerates possible Euler-angle conventions and sign flips to find
which combination best matches the observed acceleration samples.

Usage
-----
Collect a handful of frames while the sensor is held in known static poses
(e.g. resting upright, on its side, upside down).  Save them as JSON lines with
`accel` (raw counts) and `orientation` (degrees as reported by the device).

Example input (use `--samples` to point to a file):

{"accel": [-7, 2102, -2], "orientation": [-0.30, -0.58, 30.48]}
{"accel": [-31, 2102, -1], "orientation": [1.24, -1.26, 59.42]}
{"accel": [19, 1542, 344], "orientation": [16.82, 60.77, 219.37]}
{"accel": [437, 2126, 26], "orientation": [-0.38, 58.27, 217.99]}

Run:
    python3 scripts/orientation_test.py --samples samples.jsonl

The script prints the best-fitting Euler order and sign combination, along with
an error score (smaller is better).  Adjust your orientation math in the app
until the reported combination matches.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

# Default sample set pulled from a stationary capture (replace with your own).
DEFAULT_SAMPLES = [
    {"accel": [-7, 2102, -2], "orientation": [-0.30, -0.58, 30.48]},
    {"accel": [-31, 2102, -1], "orientation": [1.24, -1.26, 59.42]},
    {"accel": [19, 1542, 344], "orientation": [16.82, 60.77, 219.37]},
    {"accel": [437, 2126, 26], "orientation": [-0.38, 58.27, 217.99]},
]

ORDERS = ["xyz", "xzy", "yxz", "yzx", "zxy", "zyx"]
SIGNS = list(itertools.product([1, -1], repeat=3))


def parse_samples(path: Path | None) -> List[dict[str, Sequence[float]]]:
    if path is None:
        return DEFAULT_SAMPLES
    samples: List[dict[str, Sequence[float]]] = []
    with path.open() as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            samples.append(json.loads(line))
    return samples


def normalize(vec: Sequence[float]) -> Tuple[float, float, float]:
    x, y, z = vec
    mag = math.sqrt(x * x + y * y + z * z) or 1.0
    return (x / mag, y / mag, z / mag)


def deg2rad(deg: float) -> float:
    return deg * math.pi / 180.0


def rotation_matrix(euler: Sequence[float], order: str) -> List[List[float]]:
    ax, ay, az = map(deg2rad, euler)
    cx = math.cos(ax)
    sx = math.sin(ax)
    cy = math.cos(ay)
    sy = math.sin(ay)
    cz = math.cos(az)
    sz = math.sin(az)

    Rx = [[1, 0, 0], [0, cx, -sx], [0, sx, cx]]
    Ry = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]
    Rz = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
    matrices = {"x": Rx, "y": Ry, "z": Rz}

    result = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for axis in order:
        result = matmul(result, matrices[axis])
    return result


def matmul(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
    out = [[0.0, 0.0, 0.0] for _ in range(3)]
    for i in range(3):
        for j in range(3):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(3))
    return out


def transform(vec: Sequence[float], matrix: Sequence[Sequence[float]]) -> Tuple[float, float, float]:
    return (
        matrix[0][0] * vec[0] + matrix[0][1] * vec[1] + matrix[0][2] * vec[2],
        matrix[1][0] * vec[0] + matrix[1][1] * vec[1] + matrix[1][2] * vec[2],
        matrix[2][0] * vec[0] + matrix[2][1] * vec[1] + matrix[2][2] * vec[2],
    )


def evaluate(samples: Iterable[dict[str, Sequence[float]]]) -> None:
    gravity = (0.0, 0.0, -1.0)
    best: tuple[float, str, Tuple[int, int, int]] | None = None

    for order in ORDERS:
        for signs in SIGNS:
            total_err = 0.0
            for sample in samples:
                ori = [s * angle for s, angle in zip(signs, sample["orientation"])]
                matrix = rotation_matrix(ori, order)
                predicted = transform(gravity, matrix)
                accel = normalize(sample["accel"])
                diff = [predicted[i] - accel[i] for i in range(3)]
                total_err += sum(d * d for d in diff)
            avg_err = total_err / len(samples)
            if best is None or avg_err < best[0]:
                best = (avg_err, order, signs)

    assert best is not None
    avg_err, order, signs = best
    print("Best mapping:")
    print(f"  Euler order : {order}")
    print(f"  Sign flips  : {signs}")
    print(f"  Mean sq err : {avg_err:.6f}")
    print()
    print("Use these values to update the orientation conversion in your app.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Tune orientation mapping")
    parser.add_argument(
        "--samples",
        type=Path,
        help="Path to JSONL file of sample frames (defaults to built-in desk capture)",
    )
    args = parser.parse_args()

    samples = parse_samples(args.samples)
    if not samples:
        raise SystemExit("No samples provided")

    evaluate(samples)


if __name__ == "__main__":
    main()
