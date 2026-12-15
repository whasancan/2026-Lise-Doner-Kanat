"""Behavior tests for lise_vision: square detection, circle rejection, ground projection, tracking."""

import math
import cv2
import numpy as np

from lise_vision.ground_projector import (
    CameraIntrinsics,
    VehiclePoseEnu,
    project_pixel_to_ground_enu,
)
from lise_vision.square_detector import DetectedTargetKind, detect_squares_bgr
from lise_vision.target_tracker import TargetTracker


def _render_synthetic_field(alt_m: float = 20.0) -> tuple[np.ndarray, CameraIntrinsics]:
    intr = CameraIntrinsics.from_hfov(1280, 960, 1.3962634)
    img = np.full((960, 1280, 3), (70, 130, 80), dtype=np.uint8)  # grass BGR
    px_per_m = intr.fx / alt_m

    # Fixed-wing distractor circles (blue-ish and red-ish AND gray to prove shape rejection even if colored)
    cv2.circle(img, (320, 260), int(5.0 * px_per_m), (105, 100, 100), -1)  # 10 m gray circle
    cv2.circle(img, (960, 240), int(1.0 * px_per_m), (220, 70, 20), -1)    # 2 m blue circle distractor
    cv2.circle(img, (960, 420), int(0.6 * px_per_m), (25, 25, 225), -1)    # 1.2 m red circle distractor

    # Competition targets: 2x2 m blue square + 1x1 m red square
    s_blue = int(round(2.0 * px_per_m / 2.0))
    cv2.rectangle(img, (480 - s_blue, 600 - s_blue), (480 + s_blue, 600 + s_blue), (235, 70, 15), -1)

    s_red = int(round(1.0 * px_per_m / 2.0))
    cv2.rectangle(img, (760 - s_red, 580 - s_red), (760 + s_red, 580 + s_red), (20, 25, 235), -1)
    return img, intr


def test_detects_blue_and_red_squares_and_rejects_all_circles():
    img, intr = _render_synthetic_field(alt_m=20.0)
    dets = detect_squares_bgr(img, altitude_m=20.0, focal_length_px=intr.fx)
    by_kind = {d.kind: d for d in dets}

    assert set(by_kind.keys()) == {
        DetectedTargetKind.BLUE_SQUARE_2X2,
        DetectedTargetKind.RED_SQUARE_1X1,
    }
    assert math.isclose(by_kind[DetectedTargetKind.BLUE_SQUARE_2X2].center_u, 480.0, abs_tol=3.0)
    assert math.isclose(by_kind[DetectedTargetKind.BLUE_SQUARE_2X2].center_v, 600.0, abs_tol=3.0)
    assert math.isclose(by_kind[DetectedTargetKind.BLUE_SQUARE_2X2].estimated_side_m, 2.0, abs_tol=0.2)

    assert math.isclose(by_kind[DetectedTargetKind.RED_SQUARE_1X1].center_u, 760.0, abs_tol=3.0)
    assert math.isclose(by_kind[DetectedTargetKind.RED_SQUARE_1X1].center_v, 580.0, abs_tol=3.0)
    assert math.isclose(by_kind[DetectedTargetKind.RED_SQUARE_1X1].estimated_side_m, 1.0, abs_tol=0.15)


def test_ground_projection_maps_center_top_and_right_pixels_accurately():
    intr = CameraIntrinsics.from_hfov(1280, 960, math.pi / 2.0)  # fx = 640
    pose = VehiclePoseEnu(east=100.0, north=40.0, up=20.0, roll_rad=0.0, pitch_rad=0.0, yaw_enu_rad=0.0)

    # Center pixel hits directly below camera mount (0.07 m ahead in East)
    hit_c = project_pixel_to_ground_enu(640.0, 480.0, intr, pose, camera_offset_body_flu=(0.0, 0.0, 0.0))
    assert hit_c is not None
    assert math.isclose(hit_c[0], 100.0, abs_tol=1e-6)
    assert math.isclose(hit_c[1], 40.0, abs_tol=1e-6)

    # Top of image (v = 480 - 320 -> yn = -0.5) is +10 m forward (+East when yaw=0)
    hit_top = project_pixel_to_ground_enu(640.0, 160.0, intr, pose, camera_offset_body_flu=(0.0, 0.0, 0.0))
    assert hit_top is not None
    assert math.isclose(hit_top[0], 110.0, abs_tol=1e-6)
    assert math.isclose(hit_top[1], 40.0, abs_tol=1e-6)

    # Right of image (u = 640 + 320 -> xn = +0.5) is -10 m South when facing East
    hit_right = project_pixel_to_ground_enu(960.0, 480.0, intr, pose, camera_offset_body_flu=(0.0, 0.0, 0.0))
    assert hit_right is not None
    assert math.isclose(hit_right[0], 100.0, abs_tol=1e-6)
    assert math.isclose(hit_right[1], 30.0, abs_tol=1e-6)


def test_tracker_locks_only_after_min_confirmations_and_filters_outliers():
    tracker = TargetTracker(min_confirmations=4, max_cluster_radius_m=3.0)
    for i in range(3):
        st = tracker.update(DetectedTargetKind.BLUE_SQUARE_2X2, 90.0 + 0.1 * i, 33.0, 0.9)
        assert not st.locked
    st = tracker.update(DetectedTargetKind.BLUE_SQUARE_2X2, 90.1, 33.1, 0.92)
    assert st.locked
    assert math.isclose(st.east, 90.1, abs_tol=0.15)
    assert math.isclose(st.north, 33.0, abs_tol=0.15)

    # Wild outlier after lock does not corrupt locked position
    st_after = tracker.update(DetectedTargetKind.BLUE_SQUARE_2X2, 140.0, 50.0, 0.99)
    assert math.isclose(st_after.east, 90.1, abs_tol=0.15)
