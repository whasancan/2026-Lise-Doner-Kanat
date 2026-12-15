"""Pure deterministic Mission 1 & Mission 2 Finite State Machine (zero ROS dependencies)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from lise_flight_bridge.domain import PayloadSlot, TargetType, payload_for_target

from .field_geometry import FieldConfig, Point2D
from .figure8_planner import Waypoint3D, plan_mission1_figure8
from .lawnmower_planner import (
    plan_mission2_exit,
    plan_mission2_pole2_approach,
    plan_mission2_scan_pattern,
)


class MissionState(str, Enum):
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    M1_EXECUTE = "M1_EXECUTE"
    M2_ROUND_POLE2 = "M2_ROUND_POLE2"
    M2_SCAN_AREA = "M2_SCAN_AREA"
    M2_ALIGN_TARGET = "M2_ALIGN_TARGET"
    M2_DROP_PAYLOAD = "M2_DROP_PAYLOAD"
    M2_POST_DROP_CLIMB = "M2_POST_DROP_CLIMB"
    M2_EXIT = "M2_EXIT"
    AUTO_LAND = "AUTO_LAND"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


class ActionKind(str, Enum):
    NONE = "NONE"
    TAKEOFF = "TAKEOFF"
    GOTO = "GOTO"
    DROP_PAYLOAD = "DROP_PAYLOAD"
    LAND = "LAND"


@dataclass(frozen=True)
class FsmAction:
    kind: ActionKind
    target_wp: Waypoint3D | None = None
    takeoff_alt_m: float = 0.0
    drop_slot: PayloadSlot | None = None
    reason: str = ""


@dataclass(frozen=True)
class TelemetryInput:
    now_s: float
    connected: bool
    armed: bool
    flight_mode: str
    east: float
    north: float
    up: float
    vx: float
    vy: float
    vz: float
    failsafe_active: bool = False


@dataclass(frozen=True)
class VisionInput:
    blue_locked: bool = False
    blue_east: float = 0.0
    blue_north: float = 0.0
    red_locked: bool = False
    red_east: float = 0.0
    red_north: float = 0.0


@dataclass(frozen=True)
class MissionParams:
    m1_cruise_alt_m: float = 12.0
    m1_pole_clearance_m: float = 14.0
    m1_accept_radius_m: float = 4.5
    m2_scan_alt_m: float = 18.0
    m2_drop_alt_m: float = 6.0
    m2_pole_clearance_m: float = 14.0
    m2_lane_spacing_m: float = 15.0
    m2_scan_accept_radius_m: float = 3.5
    align_xy_tol_m: float = 0.65
    align_z_tol_m: float = 0.85
    align_max_speed_mps: float = 0.50
    align_settle_s: float = 0.6
    post_drop_wait_s: float = 1.0
    safety_return_margin_s: float = 90.0


class MissionFsm:
    """Single owner of Mission 1 and Mission 2 transitions, timers, and payload targeting."""

    def __init__(self, field: FieldConfig, params: MissionParams | None = None) -> None:
        self.field = field
        self.params = params or MissionParams()
        self.state = MissionState.IDLE
        self.mission_id = 0
        self.start_time_s: float | None = None
        self.lap = 0
        self.vision_enabled = False
        self.red_payload_dropped = False
        self.blue_payload_dropped = False
        self.min_pole_clearance_m = float("inf")
        self.status_message = "Ready"

        self._waypoints: list[Waypoint3D] = []
        self._wp_idx = 0
        self._scan_waypoints: list[Waypoint3D] = []
        self._scan_idx = 0
        self._active_target: TargetType | None = None
        self._active_target_xy: Point2D | None = None
        self._align_since_s: float | None = None
        self._drop_requested = False
        self._drop_done_time_s: float | None = None
        self._takeoff_requested = False
        self._land_requested = False

    def start(self, mission_id: int, now_s: float) -> FsmAction:
        if mission_id not in (1, 2):
            raise ValueError(f"Unsupported mission_id: {mission_id}")
        self.mission_id = mission_id
        self.start_time_s = now_s
        self.lap = 0
        self.vision_enabled = False
        self.red_payload_dropped = False
        self.blue_payload_dropped = False
        self.min_pole_clearance_m = float("inf")
        self._active_target = None
        self._active_target_xy = None
        self._align_since_s = None
        self._drop_requested = False
        self._drop_done_time_s = None
        self._takeoff_requested = True
        self._land_requested = False

        if mission_id == 1:
            self._waypoints = plan_mission1_figure8(
                self.field,
                cruise_alt_m=self.params.m1_cruise_alt_m,
                pole_clearance_m=self.params.m1_pole_clearance_m,
            )
            self._wp_idx = 0
            alt = self.params.m1_cruise_alt_m
        else:
            self._waypoints = plan_mission2_pole2_approach(
                self.field,
                scan_alt_m=self.params.m2_scan_alt_m,
                pole_clearance_m=self.params.m2_pole_clearance_m,
            )
            self._wp_idx = 0
            self._scan_waypoints = plan_mission2_scan_pattern(
                self.field,
                scan_alt_m=self.params.m2_scan_alt_m,
                lane_spacing_m=self.params.m2_lane_spacing_m,
            )
            self._scan_idx = 0
            alt = self.params.m2_scan_alt_m

        self.state = MissionState.TAKEOFF
        self.status_message = f"Mission {mission_id} takeoff to {alt:.1f} m"
        return FsmAction(kind=ActionKind.TAKEOFF, takeoff_alt_m=alt)

    def abort(self, reason: str) -> FsmAction:
        self.vision_enabled = False
        self.state = MissionState.ABORTED
        self.status_message = f"Aborted ({reason}) -> LAND"
        self._land_requested = True
        return FsmAction(kind=ActionKind.LAND, reason=reason)

    def notify_drop_result(self, slot: PayloadSlot, success: bool, now_s: float) -> None:
        if success:
            if slot == PayloadSlot.RED_PAYLOAD:
                self.red_payload_dropped = True
            else:
                self.blue_payload_dropped = True
            self._drop_done_time_s = now_s
            self._active_target = None
            self._active_target_xy = None
            self.state = MissionState.M2_POST_DROP_CLIMB
            self.status_message = f"Dropped {slot.name}; climbing"
        else:
            self._drop_requested = False
            self.status_message = f"Drop retry for {slot.name}"

    def elapsed_s(self, now_s: float) -> float:
        if self.start_time_s is None:
            return 0.0
        return max(0.0, now_s - self.start_time_s)

    def _pick_next_target(self, tel: TelemetryInput, vis: VisionInput) -> tuple[TargetType, Point2D] | None:
        candidates: list[tuple[float, TargetType, Point2D]] = []
        pos = Point2D(tel.east, tel.north)
        if vis.blue_locked and not self.red_payload_dropped:
            pt = Point2D(vis.blue_east, vis.blue_north)
            candidates.append((pos.distance_to(pt), TargetType.BLUE_SQUARE_2X2, pt))
        if vis.red_locked and not self.blue_payload_dropped:
            pt = Point2D(vis.red_east, vis.red_north)
            candidates.append((pos.distance_to(pt), TargetType.RED_SQUARE_1X1, pt))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        _, kind, pt = candidates[0]
        return kind, pt

    def step(self, tel: TelemetryInput, vis: VisionInput) -> FsmAction:
        if self.state in (MissionState.IDLE, MissionState.COMPLETE, MissionState.ABORTED):
            return FsmAction(kind=ActionKind.NONE)

        if tel.failsafe_active and self.state not in (MissionState.TAKEOFF, MissionState.AUTO_LAND):
            return self.abort("failsafe_active")

        pos2d = Point2D(tel.east, tel.north)
        clearance = self.field.min_pole_clearance_m(pos2d)
        if tel.up > 1.5 and clearance < self.min_pole_clearance_m:
            self.min_pole_clearance_m = clearance

        elapsed = self.elapsed_s(tel.now_s)
        timeout = (
            self.field.mission1_timeout_s if self.mission_id == 1 else self.field.mission2_timeout_s
        )
        if elapsed > timeout and self.state != MissionState.AUTO_LAND:
            return self.abort(f"mission_{self.mission_id}_timeout")

        if self.state == MissionState.TAKEOFF:
            target_alt = self.params.m1_cruise_alt_m if self.mission_id == 1 else self.params.m2_scan_alt_m
            if tel.armed and tel.up >= target_alt - 1.2:
                if self.mission_id == 1:
                    self.state = MissionState.M1_EXECUTE
                    self.status_message = "Mission 1 figure-8 started"
                else:
                    self.state = MissionState.M2_ROUND_POLE2
                    self.status_message = "Mission 2 rounding Pole 2 outside (vision gated)"
                return FsmAction(kind=ActionKind.GOTO, target_wp=self._waypoints[0])
            return FsmAction(kind=ActionKind.NONE)

        if self.state == MissionState.M1_EXECUTE:
            wp = self._waypoints[self._wp_idx]
            if wp.tag.startswith("LAP1"):
                self.lap = 1
            elif wp.tag.startswith("LAP2"):
                self.lap = 2
            tol = 2.5 if wp.tag in ("FINISH_LINE", "LAND_ENTRY") else self.params.m1_accept_radius_m
            if math.dist((tel.east, tel.north, tel.up), (wp.x, wp.y, wp.z)) <= tol:
                self._wp_idx += 1
                if self._wp_idx >= len(self._waypoints):
                    self.state = MissionState.AUTO_LAND
                    self._land_requested = True
                    self.status_message = "Mission 1 finish line crossed -> LAND"
                    return FsmAction(kind=ActionKind.LAND, reason="mission_1_complete")
                wp = self._waypoints[self._wp_idx]
            return FsmAction(kind=ActionKind.GOTO, target_wp=wp)

        if self.state == MissionState.M2_ROUND_POLE2:
            # Rule 10.2.2: vision stays OFF until Pole 2 outside pass finishes
            self.vision_enabled = False
            wp = self._waypoints[self._wp_idx]
            if math.dist((tel.east, tel.north, tel.up), (wp.x, wp.y, wp.z)) <= self.params.m1_accept_radius_m:
                self._wp_idx += 1
                if self._wp_idx >= len(self._waypoints):
                    self.state = MissionState.M2_SCAN_AREA
                    self.vision_enabled = True
                    self.status_message = "Pole 2 cleared -> scanning 30x100 m area"
                    return FsmAction(kind=ActionKind.GOTO, target_wp=self._scan_waypoints[0])
                wp = self._waypoints[self._wp_idx]
            return FsmAction(kind=ActionKind.GOTO, target_wp=wp)

        if self.state == MissionState.M2_SCAN_AREA:
            self.vision_enabled = True
            if self.red_payload_dropped and self.blue_payload_dropped:
                return self._enter_m2_exit()

            if elapsed >= (timeout - self.params.safety_return_margin_s):
                return self._enter_m2_exit()

            picked = self._pick_next_target(tel, vis)
            if picked is not None:
                self._active_target, self._active_target_xy = picked
                self._align_since_s = None
                self._drop_requested = False
                self.state = MissionState.M2_ALIGN_TARGET
                self.status_message = f"Aligning over {self._active_target.name}"
                wp = Waypoint3D(
                    self._active_target_xy.x,
                    self._active_target_xy.y,
                    self.params.m2_drop_alt_m,
                    "ALIGN_TARGET",
                )
                return FsmAction(kind=ActionKind.GOTO, target_wp=wp)

            if self._scan_idx >= len(self._scan_waypoints):
                return self._enter_m2_exit()

            wp = self._scan_waypoints[self._scan_idx]
            if math.dist((tel.east, tel.north, tel.up), (wp.x, wp.y, wp.z)) <= self.params.m2_scan_accept_radius_m:
                self._scan_idx += 1
                if self._scan_idx >= len(self._scan_waypoints):
                    return self._enter_m2_exit()
                wp = self._scan_waypoints[self._scan_idx]
            return FsmAction(kind=ActionKind.GOTO, target_wp=wp)

        if self.state == MissionState.M2_ALIGN_TARGET:
            assert self._active_target is not None and self._active_target_xy is not None
            # Keep refining target center with latest locked vision coordinates
            if self._active_target == TargetType.BLUE_SQUARE_2X2 and vis.blue_locked:
                self._active_target_xy = Point2D(vis.blue_east, vis.blue_north)
            elif self._active_target == TargetType.RED_SQUARE_1X1 and vis.red_locked:
                self._active_target_xy = Point2D(vis.red_east, vis.red_north)

            tx, ty = self._active_target_xy.x, self._active_target_xy.y
            tz = self.params.m2_drop_alt_m
            xy_err = math.hypot(tel.east - tx, tel.north - ty)
            z_err = abs(tel.up - tz)
            horiz_speed = math.hypot(tel.vx, tel.vy)

            if (
                xy_err <= self.params.align_xy_tol_m
                and z_err <= self.params.align_z_tol_m
                and horiz_speed <= self.params.align_max_speed_mps
            ):
                if self._align_since_s is None:
                    self._align_since_s = tel.now_s
                elif (tel.now_s - self._align_since_s) >= self.params.align_settle_s:
                    self.state = MissionState.M2_DROP_PAYLOAD
                    self._drop_requested = True
                    slot = payload_for_target(self._active_target)
                    self.status_message = f"Releasing {slot.name} over {self._active_target.name}"
                    return FsmAction(kind=ActionKind.DROP_PAYLOAD, drop_slot=slot)
            else:
                self._align_since_s = None

            return FsmAction(
                kind=ActionKind.GOTO, target_wp=Waypoint3D(tx, ty, tz, "ALIGN_TARGET")
            )

        if self.state == MissionState.M2_DROP_PAYLOAD:
            return FsmAction(kind=ActionKind.NONE)

        if self.state == MissionState.M2_POST_DROP_CLIMB:
            if self._drop_done_time_s is not None and (tel.now_s - self._drop_done_time_s) < self.params.post_drop_wait_s:
                return FsmAction(kind=ActionKind.NONE)
            if self.red_payload_dropped and self.blue_payload_dropped:
                return self._enter_m2_exit()
            climb_wp = Waypoint3D(tel.east, tel.north, self.params.m2_scan_alt_m, "POST_DROP_CLIMB")
            if tel.up >= self.params.m2_scan_alt_m - 2.0:
                self.state = MissionState.M2_SCAN_AREA
                self.status_message = "Resuming scan for second target"
                next_wp = (
                    self._scan_waypoints[self._scan_idx]
                    if self._scan_idx < len(self._scan_waypoints)
                    else climb_wp
                )
                return FsmAction(kind=ActionKind.GOTO, target_wp=next_wp)
            return FsmAction(kind=ActionKind.GOTO, target_wp=climb_wp)

        if self.state == MissionState.M2_EXIT:
            self.vision_enabled = False
            wp = self._waypoints[self._wp_idx]
            tol = 2.5 if wp.tag in ("FINISH_LINE", "LAND_ENTRY") else self.params.m1_accept_radius_m
            if math.dist((tel.east, tel.north, tel.up), (wp.x, wp.y, wp.z)) <= tol:
                self._wp_idx += 1
                if self._wp_idx >= len(self._waypoints):
                    self.state = MissionState.AUTO_LAND
                    self._land_requested = True
                    self.status_message = "Mission 2 finish line crossed -> LAND"
                    return FsmAction(kind=ActionKind.LAND, reason="mission_2_complete")
                wp = self._waypoints[self._wp_idx]
            return FsmAction(kind=ActionKind.GOTO, target_wp=wp)

        if self.state == MissionState.AUTO_LAND:
            if not tel.armed and tel.up < 0.4:
                self.state = MissionState.COMPLETE
                self.status_message = f"Mission {self.mission_id} complete and disarmed"
            return FsmAction(kind=ActionKind.NONE)

        return FsmAction(kind=ActionKind.NONE)

    def _enter_m2_exit(self) -> FsmAction:
        self.vision_enabled = False
        self._waypoints = plan_mission2_exit(
            self.field,
            cruise_alt_m=self.params.m1_cruise_alt_m,
            pole_clearance_m=self.params.m2_pole_clearance_m,
        )
        self._wp_idx = 0
        self.state = MissionState.M2_EXIT
        self.status_message = "Exiting via Pole 1 outside -> Finish Line"
        return FsmAction(kind=ActionKind.GOTO, target_wp=self._waypoints[0])
