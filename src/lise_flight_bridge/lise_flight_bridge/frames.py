"""Pure ENU <-> NED frame conversions and MAVLink setpoint bitmask builders."""

from __future__ import annotations

import math
from dataclasses import dataclass

MODE_POSITION = 0
MODE_POSITION_VELOCITY = 1
MODE_VELOCITY = 2

_IGNORE_POS = 0b0000_0000_0111
_IGNORE_VEL = 0b0000_0011_1000
_IGNORE_ACC = 0b0001_1100_0000
_IGNORE_YAW = 1 << 10
_IGNORE_YAW_RATE = 1 << 11


@dataclass(frozen=True)
class EnuVec3:
    east: float
    north: float
    up: float


@dataclass(frozen=True)
class NedVec3:
    north: float
    east: float
    down: float


def enu_to_ned(vec: EnuVec3) -> NedVec3:
    return NedVec3(north=vec.north, east=vec.east, down=-vec.up)


def ned_to_enu(vec: NedVec3) -> EnuVec3:
    return EnuVec3(east=vec.east, north=vec.north, up=-vec.down)


def wrap_angle_rad(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def enu_yaw_to_ned_yaw(yaw_enu_rad: float) -> float:
    return wrap_angle_rad(math.pi / 2.0 - yaw_enu_rad)


def ned_yaw_to_enu_yaw(yaw_ned_rad: float) -> float:
    return wrap_angle_rad(math.pi / 2.0 - yaw_ned_rad)


def build_local_ned_type_mask(control_mode: int, use_yaw: bool) -> int:
    mask = _IGNORE_ACC | _IGNORE_YAW_RATE
    if control_mode == MODE_POSITION:
        mask |= _IGNORE_VEL
    elif control_mode == MODE_POSITION_VELOCITY:
        pass
    elif control_mode == MODE_VELOCITY:
        mask |= _IGNORE_POS
    else:
        raise ValueError(f"Unsupported control_mode: {control_mode}")

    if not use_yaw:
        mask |= _IGNORE_YAW
    return mask
