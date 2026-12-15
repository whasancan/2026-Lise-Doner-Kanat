#!/usr/bin/env python3
"""Randomize the 2x2 m blue square and 1x1 m red square inside the 30x100 m scan zone."""

import argparse
import json
import math
import random
import subprocess
import sys

SCAN_X_MIN = 55.0
SCAN_X_MAX = 155.0
SCAN_Y_MIN = 25.0
SCAN_Y_MAX = 55.0
DISTRACTORS = [(90.0, 46.0, 5.0), (122.0, 46.0, 1.0)]
TARGET_Z = 0.012


def _far_from_distractors(x: float, y: float, half_size: float, margin: float = 2.0) -> bool:
    for dx, dy, radius in DISTRACTORS:
        if math.hypot(x - dx, y - dy) < (radius + half_size + margin):
            return False
    return True


def sample_target_positions(seed: int | None = None) -> tuple[tuple[float, float], tuple[float, float]]:
    rng = random.Random(seed)
    for _ in range(500):
        bx = rng.uniform(SCAN_X_MIN + 2.0, SCAN_X_MAX - 2.0)
        by = rng.uniform(SCAN_Y_MIN + 2.0, SCAN_Y_MAX - 2.0)
        if not _far_from_distractors(bx, by, half_size=1.0):
            continue
        rx = rng.uniform(SCAN_X_MIN + 1.5, SCAN_X_MAX - 1.5)
        ry = rng.uniform(SCAN_Y_MIN + 1.5, SCAN_Y_MAX - 1.5)
        if not _far_from_distractors(rx, ry, half_size=0.5):
            continue
        if math.hypot(bx - rx, by - ry) < 8.0:
            continue
        return (round(bx, 2), round(by, 2)), (round(rx, 2), round(ry, 2))
    raise RuntimeError("Failed to sample non-overlapping target coordinates")


def set_gz_pose(world: str, model_name: str, x: float, y: float, z: float) -> None:
    req = f'name: "{model_name}", position: {{x: {x}, y: {y}, z: {z}}}'
    cmd = [
        "gz", "service",
        "-s", f"/world/{world}/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", req,
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise RuntimeError(f"gz service failed for {model_name}: {result.stderr.strip()}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Randomize Mission 2 targets in malatya_field")
    parser.add_argument("--world", default="malatya_field")
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    blue_xy, red_xy = sample_target_positions(seed=args.seed)
    if not args.dry_run:
        set_gz_pose(args.world, "target_blue_2x2", blue_xy[0], blue_xy[1], TARGET_Z)
        set_gz_pose(args.world, "target_red_1x1", red_xy[0], red_xy[1], TARGET_Z)

    print(json.dumps({
        "target_blue_2x2": {"x": blue_xy[0], "y": blue_xy[1]},
        "target_red_1x1": {"x": red_xy[0], "y": red_xy[1]},
    }))
    return 0


if __name__ == "__main__":
    sys.exit(main())
