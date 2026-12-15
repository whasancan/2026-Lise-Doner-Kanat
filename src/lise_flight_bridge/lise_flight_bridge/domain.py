"""Pure domain models enforcing competition safety and inverse-color payload rules."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum


class ArduCopterMode(IntEnum):
    STABILIZE = 0
    ALT_HOLD = 2
    AUTO = 3
    GUIDED = 4
    LOITER = 5
    RTL = 6
    LAND = 9
    BRAKE = 17


FORBIDDEN_MODES: frozenset[ArduCopterMode] = frozenset({ArduCopterMode.RTL})


class TargetType(IntEnum):
    BLUE_SQUARE_2X2 = 1
    RED_SQUARE_1X1 = 2


class PayloadSlot(IntEnum):
    RED_PAYLOAD = 0
    BLUE_PAYLOAD = 1


@dataclass(frozen=True)
class ServoSpec:
    channel: int
    closed_pwm: int
    open_pwm: int
    sim_detach_topic: str


TARGET_TO_PAYLOAD: dict[TargetType, PayloadSlot] = {
    TargetType.BLUE_SQUARE_2X2: PayloadSlot.RED_PAYLOAD,
    TargetType.RED_SQUARE_1X1: PayloadSlot.BLUE_PAYLOAD,
}

SLOT_SPECS: dict[PayloadSlot, ServoSpec] = {
    PayloadSlot.RED_PAYLOAD: ServoSpec(
        channel=9,
        closed_pwm=1100,
        open_pwm=1900,
        sim_detach_topic="/lise/payload_red/detach",
    ),
    PayloadSlot.BLUE_PAYLOAD: ServoSpec(
        channel=10,
        closed_pwm=1100,
        open_pwm=1900,
        sim_detach_topic="/lise/payload_blue/detach",
    ),
}


def validate_requested_mode(mode: ArduCopterMode) -> ArduCopterMode:
    if mode in FORBIDDEN_MODES:
        raise ValueError(
            "RTL mode is forbidden for rotary-wing fail-safe (rule 9.2); use LAND instead"
        )
    return mode


def abort_target_mode() -> ArduCopterMode:
    return ArduCopterMode.LAND


def payload_for_target(target: TargetType) -> PayloadSlot:
    return TARGET_TO_PAYLOAD[target]


class PayloadBay:
    """Tracks physical release state for the two competition payload slots."""

    def __init__(self) -> None:
        self._dropped: set[PayloadSlot] = set()

    def is_dropped(self, slot: PayloadSlot) -> bool:
        return slot in self._dropped

    def remaining_count(self) -> int:
        return len(SLOT_SPECS) - len(self._dropped)

    def release(self, slot: PayloadSlot) -> ServoSpec:
        if not isinstance(slot, PayloadSlot):
            slot = PayloadSlot(slot)
        if slot in self._dropped:
            raise ValueError(f"Payload slot {slot.name} was already released")
        self._dropped.add(slot)
        return SLOT_SPECS[slot]

    def reset(self) -> None:
        self._dropped.clear()
