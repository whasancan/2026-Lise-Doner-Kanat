"""Pure pinhole + attitude-compensated projection from downward camera pixels to ENU ground."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_rad: float) -> "CameraIntrinsics":
        fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
        return cls(
            width=width,
            height=height,
            fx=fx,
            fy=fx,
            cx=width / 2.0,
            cy=height / 2.0,
        )


@dataclass(frozen=True)
class VehiclePoseEnu:
    east: float
    north: float
    up: float
    roll_rad: float
    pitch_rad: float
    yaw_enu_rad: float


def _rotation_enu_from_body(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def project_pixel_to_ground_enu(
    u: float,
    v: float,
    intrinsics: CameraIntrinsics,
    pose: VehiclePoseEnu,
    camera_offset_body_flu: tuple[float, float, float] = (0.07, 0.0, -0.045),
    ground_z_m: float = 0.0,
) -> tuple[float, float] | None:
    """Project pixel (u, v) from a straight-downward camera onto horizontal plane z = ground_z_m."""
    xn = (u - intrinsics.cx) / intrinsics.fx
    yn = (v - intrinsics.cy) / intrinsics.fy

    # Downward camera mounted at pitch +90 deg in body FLU:
    # optical +Z -> body -Z (down), image +u -> body -Y (right), image +v -> body -X (aft)
    ray_body = np.array([-yn, -xn, -1.0], dtype=float)
    r_enu_body = _rotation_enu_from_body(pose.roll_rad, pose.pitch_rad, pose.yaw_enu_rad)
    ray_enu = r_enu_body @ ray_body
    if ray_enu[2] >= -0.15:
        return None

    cam_origin = np.array([pose.east, pose.north, pose.up], dtype=float) + (
        r_enu_body @ np.array(camera_offset_body_flu, dtype=float)
    )
    dz = cam_origin[2] - ground_z_m
    if dz <= 0.1:
        return None

    scale = -dz / ray_enu[2]
    hit = cam_origin + scale * ray_enu
    return float(hit[0]), float(hit[1])
