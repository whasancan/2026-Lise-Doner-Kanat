"""Behavior tests for Mission 2 target randomization within the 30x100 m scan zone."""

import importlib.util
import math
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "lise_sim" / "scripts" / "randomize_targets.py"
SPEC = importlib.util.spec_from_file_location("randomize_targets", MODULE_PATH)
MOD = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
SPEC.loader.exec_module(MOD)


def test_sampled_targets_stay_inside_scan_zone_and_clear_of_distractors():
    for seed in range(50):
        (bx, by), (rx, ry) = MOD.sample_target_positions(seed=seed)

        assert MOD.SCAN_X_MIN + 1.0 <= bx <= MOD.SCAN_X_MAX - 1.0
        assert MOD.SCAN_Y_MIN + 1.0 <= by <= MOD.SCAN_Y_MAX - 1.0
        assert MOD.SCAN_X_MIN + 0.5 <= rx <= MOD.SCAN_X_MAX - 0.5
        assert MOD.SCAN_Y_MIN + 0.5 <= ry <= MOD.SCAN_Y_MAX - 0.5

        assert math.hypot(bx - rx, by - ry) >= 8.0
        for dx, dy, radius in MOD.DISTRACTORS:
            assert math.hypot(bx - dx, by - dy) >= radius + 1.0
            assert math.hypot(rx - dx, ry - dy) >= radius + 0.5
