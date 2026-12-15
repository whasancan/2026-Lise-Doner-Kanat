"""Behavior tests for ENU <-> NED conversions and MAVLink setpoint masks."""

import math
import pytest

from lise_flight_bridge.frames import (
    MODE_POSITION,
    MODE_POSITION_VELOCITY,
    MODE_VELOCITY,
    EnuVec3,
    NedVec3,
    build_local_ned_type_mask,
    enu_to_ned,
    enu_yaw_to_ned_yaw,
    ned_to_enu,
    ned_yaw_to_enu_yaw,
    wrap_angle_rad,
)


def test_enu_to_ned_maps_east_north_up_to_north_east_down():
    ned = enu_to_ned(EnuVec3(east=12.5, north=-4.0, up=15.0))
    assert ned == NedVec3(north=-4.0, east=12.5, down=-15.0)


def test_enu_ned_round_trip_is_exact():
    original = EnuVec3(east=180.0, north=15.0, up=20.0)
    assert ned_to_enu(enu_to_ned(original)) == original


@pytest.mark.parametrize(
    ("yaw_enu", "expected_yaw_ned"),
    [
        (0.0, math.pi / 2.0),          # East in ENU -> +90 deg in NED
        (math.pi / 2.0, 0.0),          # North in ENU -> 0 deg in NED
        (-math.pi / 2.0, -math.pi),    # South in ENU -> -180 deg in NED (wrapped to [-pi, pi))
        (math.pi, -math.pi / 2.0),     # West in ENU -> -90 deg in NED
    ],
)
def test_yaw_conversions_match_compass_directions(yaw_enu, expected_yaw_ned):
    got = enu_yaw_to_ned_yaw(yaw_enu)
    assert math.isclose(got, expected_yaw_ned, abs_tol=1e-9)
    assert math.isclose(
        wrap_angle_rad(ned_yaw_to_enu_yaw(got) - yaw_enu), 0.0, abs_tol=1e-9
    )


def test_type_mask_ignores_velocity_in_position_mode():
    mask_with_yaw = build_local_ned_type_mask(MODE_POSITION, use_yaw=True)
    mask_no_yaw = build_local_ned_type_mask(MODE_POSITION, use_yaw=False)
    assert mask_with_yaw == 0x09F8
    assert mask_no_yaw == 0x0DF8


def test_type_mask_ignores_position_in_velocity_mode():
    assert build_local_ned_type_mask(MODE_VELOCITY, use_yaw=False) == 0x0DC7
    assert build_local_ned_type_mask(MODE_POSITION_VELOCITY, use_yaw=True) == 0x09C0


def test_type_mask_rejects_unknown_mode():
    with pytest.raises(ValueError):
        build_local_ned_type_mask(99, use_yaw=False)
