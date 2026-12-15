"""Behavior tests for competition failsafe policy and inverse-color payload mapping."""

import pytest

from lise_flight_bridge.domain import (
    ArduCopterMode,
    PayloadBay,
    PayloadSlot,
    TargetType,
    abort_target_mode,
    payload_for_target,
    validate_requested_mode,
)


def test_rtl_mode_is_rejected_and_abort_always_lands():
    with pytest.raises(ValueError):
        validate_requested_mode(ArduCopterMode.RTL)
    assert validate_requested_mode(ArduCopterMode.GUIDED) == ArduCopterMode.GUIDED
    assert abort_target_mode() == ArduCopterMode.LAND


def test_inverse_color_target_to_payload_mapping():
    assert payload_for_target(TargetType.BLUE_SQUARE_2X2) == PayloadSlot.RED_PAYLOAD
    assert payload_for_target(TargetType.RED_SQUARE_1X1) == PayloadSlot.BLUE_PAYLOAD


def test_payload_bay_releases_each_slot_once_with_distinct_servos():
    bay = PayloadBay()
    assert bay.remaining_count() == 2

    red_spec = bay.release(PayloadSlot.RED_PAYLOAD)
    assert red_spec.channel == 9
    assert red_spec.sim_detach_topic == "/lise/payload_red/detach"
    assert bay.is_dropped(PayloadSlot.RED_PAYLOAD)
    assert bay.remaining_count() == 1

    with pytest.raises(ValueError):
        bay.release(PayloadSlot.RED_PAYLOAD)

    blue_spec = bay.release(PayloadSlot.BLUE_PAYLOAD)
    assert blue_spec.channel == 10
    assert blue_spec.sim_detach_topic == "/lise/payload_blue/detach"
    assert bay.remaining_count() == 0
