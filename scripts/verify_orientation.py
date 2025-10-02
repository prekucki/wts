#!/usr/bin/env python3
"""Verify a guided calibration capture for consistency.

This script checks the JSONL file produced by the Rust CLI (`--jsonl` option)
against the expected guided test sequence:

1. Baseline (initial)
2. Four +90° rotations about Z
3. Four +90° rotations about Y
4. Four +90° rotations about X
5. Baseline post-rotations
6. Four elevation up/down cycles
7. Final baseline

For every phase it reports:
  * frame count
  * average raw acceleration (mg)
  * average calibrated orientation (deg)
  * average gravity vector (unit vector)
  * deviation of gravity from unit length
  * rotation delta (degrees) between consecutive steps (for rotations)

Usage:
    python3 scripts/verify_orientation.py scans.jsonl

Exit status is non-zero if critical problems are detected (e.g., missing phase,
insufficient frames, large gravity error).
"""
from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Tuple

EXPECTED_PHASES = [
    "baseline_initial",
    "rotate_z_1",
    "rotate_z_2",
    "rotate_z_3",
    "rotate_z_4",
    "rotate_y_1",
    "rotate_y_2",
    "rotate_y_3",
    "rotate_y_4",
    "rotate_x_1",
    "rotate_x_2",
    "rotate_x_3",
    "rotate_x_4",
    "baseline_post_rotation",
    "elevation_raise_1",
    "elevation_lower_1",
    "elevation_raise_2",
    "elevation_lower_2",
    "elevation_raise_3",
    "elevation_lower_3",
    "elevation_raise_4",
    "elevation_lower_4",
    "baseline_final",
]

ROTATION_EXPECTATIONS = {
    "rotate_z": [0.0, 90.0, 180.0, 270.0, 360.0],
    "rotate_y": [0.0, 90.0, 180.0, 270.0, 360.0],
    "rotate_x": [0.0, 90.0, 180.0, 270.0, 360.0],
}

MIN_FRAMES = 20
GRAVITY_TOLERANCE = 0.05  # allowable deviation from unit vector
ROTATION_TOLERANCE = 15.0  # degrees difference between steps


@dataclass
class PhaseStats:
    count: int = 0
    avg_accel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    avg_orientation: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    avg_gravity: Tuple[float, float, float] = (0.0, 0.0, 0.0)


def parse_jsonl(path: Path) -> Iterable[dict]:
    with path.open() as fh:
        for line in fh:
            if not line.strip():
                continue
            yield json.loads(line)


def mean(values: Iterable[Tuple[float, float, float]]) -> Tuple[float, float, float]:
    xs, ys, zs = zip(*values)
    n = len(xs)
    return (sum(xs) / n, sum(ys) / n, sum(zs) / n)


def norm(vec: Tuple[float, float, float]) -> float:
    x, y, z = vec
    return math.sqrt(x * x + y * y + z * z)


def angle_between(v1: Tuple[float, float, float], v2: Tuple[float, float, float]) -> float:
    dot = sum(a * b for a, b in zip(v1, v2))
    return math.degrees(math.acos(max(-1.0, min(1.0, dot / (norm(v1) * norm(v2) or 1.0)))))


def summarise(path: Path) -> Tuple[List[str], dict]:
    phases: defaultdict[str, list] = defaultdict(list)
    for entry in parse_jsonl(path):
        phase = entry.get("phase", "unknown")
        phases[phase].append(entry)

    missing = [phase for phase in EXPECTED_PHASES if phase not in phases]
    stats = {}
    for phase_name, entries in phases.items():
        ori = [tuple(entry["orientation"]) for entry in entries]
        gravity = [tuple(entry.get("gravity", [0.0, 0.0, 0.0])) for entry in entries]
        accel = [tuple(entry["accel"]) for entry in entries]
        stats[phase_name] = PhaseStats(
            count=len(entries),
            avg_accel=mean(accel),
            avg_orientation=mean(ori),
            avg_gravity=mean(gravity),
        )
    return missing, stats


def verify(path: Path) -> int:
    missing, stats = summarise(path)
    exit_code = 0

    if missing:
        print("Missing phases:", ", ".join(missing))
        exit_code = 1

    for phase_name in EXPECTED_PHASES:
        if phase_name not in stats:
            continue
        phase_stats = stats[phase_name]
        print(f"\n{phase_name}:")
        print(f"  Frames: {phase_stats.count}")
        print(
            "  Avg accel (counts): [{:+7.1}, {:+7.1}, {:+7.1}]".format(
                *phase_stats.avg_accel
            )
        )
        print(
            "  Avg orient (deg):   [{:+7.2}, {:+7.2}, {:+7.2}]".format(
                *phase_stats.avg_orientation
            )
        )
        print(
            "  Avg gravity:        [{:+6.3}, {:+6.3}, {:+6.3}] (norm {:.3f})".format(
                *phase_stats.avg_gravity,
                norm(phase_stats.avg_gravity),
            )
        )

        if phase_stats.count < MIN_FRAMES:
            print("  ⚠ Not enough frames captured; hold may have been too short.")
            exit_code = 1
        if abs(norm(phase_stats.avg_gravity) - 1.0) > GRAVITY_TOLERANCE:
            print("  ⚠ Gravity vector deviates from unit length; orientation may be off.")
            exit_code = 1

    rotation_angles = []
    for axis in ("z", "y", "x"):
        angles = []
        for step in range(1, 5):
            key = f"rotate_{axis}_{step}"
            if key in stats:
                angles.append(stats[key].avg_orientation)
        if angles:
            rotation_angles.append((axis, angles))

    for axis, angles in rotation_angles:
        diffs = []
        for i in range(1, len(angles)):
            prev = angles[i - 1]
            curr = angles[i]
            diffs.append(angle_between(prev, curr))
        if diffs:
            print(f"\nRotation deltas for {axis.upper()} axis: {[round(d, 1) for d in diffs]} deg")
            expected = ROTATION_EXPECTATIONS[f"rotate_{axis}"]
            for step, diff in enumerate(diffs, start=1):
                expected_delta = expected[step] - expected[step - 1]
                if abs(diff - expected_delta) > ROTATION_TOLERANCE:
                    print(
                        f"  ⚠ Step {step}: expected ~{expected_delta}°, observed {diff:.1f}°."
                    )
                    exit_code = 1

    return exit_code


def main() -> None:
    parser = argparse.ArgumentParser(description="Verify WTStance calibration capture")
    parser.add_argument("samples", type=Path, help="Path to scans.jsonl (from the CLI)")
    args = parser.parse_args()

    if not args.samples.exists():
        raise SystemExit(f"File not found: {args.samples}")

    exit_code = verify(args.samples)
    if exit_code == 0:
        print("\n✔ Verification passed.Orientation and gravity look consistent.")
    else:
        print("\n✖ Verification detected issues; see warnings above.")
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
