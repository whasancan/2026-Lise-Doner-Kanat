"""Thin pymavlink transport client for ArduCopter (SITL and Cube Orange+)."""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, replace

from pymavlink import mavutil

from .domain import ArduCopterMode, abort_target_mode, validate_requested_mode
from .frames import (
    EnuVec3,
    NedVec3,
    build_local_ned_type_mask,
    enu_to_ned,
    enu_yaw_to_ned_yaw,
    ned_to_enu,
    ned_yaw_to_enu_yaw,
)

LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class VehicleSnapshot:
    connected: bool = False
    armed: bool = False
    guided: bool = False
    land_detected: bool = True
    failsafe_active: bool = False
    flight_mode: str = "UNKNOWN"
    has_local_position: bool = False
    position_enu: EnuVec3 = EnuVec3(0.0, 0.0, 0.0)
    velocity_enu: EnuVec3 = EnuVec3(0.0, 0.0, 0.0)
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_enu_rad: float = 0.0
    latitude_deg: float = 0.0
    longitude_deg: float = 0.0
    relative_alt_m: float = 0.0
    battery_voltage_v: float = 0.0
    battery_remaining_pct: float = -1.0
    last_heartbeat_mono: float = 0.0
    last_statustext: str = ""


class ArduCopterClient:
    """Single owner of the pymavlink connection to ArduCopter."""

    def __init__(self, connection_url: str, baud: int = 921600, on_statustext=None) -> None:
        self._url = connection_url
        self._baud = baud
        self._on_statustext = on_statustext
        self._conn = None
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._ack_event = threading.Event()
        self._ack_cmd: int | None = None
        self._ack_result: int | None = None
        self._snapshot = VehicleSnapshot()
        self._stop_event = threading.Event()
        self._reader_thread: threading.Thread | None = None
        self._boot_mono = time.monotonic()

    def connect(self, timeout_s: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            try:
                conn = mavutil.mavlink_connection(self._url, baud=self._baud, autoreconnect=True)
                hb = conn.wait_heartbeat(timeout=3.0)
                if hb is not None:
                    self._conn = conn
                    self._update_from_heartbeat(hb)
                    self._request_streams()
                    self._stop_event.clear()
                    self._reader_thread = threading.Thread(
                        target=self._reader_loop, name="arducopter-mavlink-rx", daemon=True
                    )
                    self._reader_thread.start()
                    return
                conn.close()
            except Exception as exc:
                last_err = exc
                time.sleep(0.5)
        raise TimeoutError(f"Timed out waiting for ArduCopter heartbeat on {self._url}: {last_err}")

    def close(self) -> None:
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=2.0)
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

    def snapshot(self) -> VehicleSnapshot:
        with self._lock:
            snap = self._snapshot
        if snap.connected and (time.monotonic() - snap.last_heartbeat_mono) > 3.0:
            return replace(snap, connected=False)
        return snap

    def _request_streams(self) -> None:
        assert self._conn is not None
        with self._send_lock:
            self._conn.mav.request_data_stream_send(
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                20,
                1,
            )
            intervals = (
                (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 200_000),
            )
            for msg_id, interval_us in intervals:
                self._conn.mav.command_long_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    float(msg_id),
                    float(interval_us),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                )

    def _reader_loop(self) -> None:
        assert self._conn is not None
        while not self._stop_event.is_set():
            try:
                msg = self._conn.recv_match(blocking=True, timeout=0.2)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                self._update_from_heartbeat(msg)
            elif mtype == "LOCAL_POSITION_NED":
                pos = ned_to_enu(NedVec3(north=msg.x, east=msg.y, down=msg.z))
                vel = ned_to_enu(NedVec3(north=msg.vx, east=msg.vy, down=msg.vz))
                with self._lock:
                    self._snapshot = replace(
                        self._snapshot,
                        has_local_position=True,
                        position_enu=pos,
                        velocity_enu=vel,
                    )
            elif mtype == "ATTITUDE":
                yaw_enu = ned_yaw_to_enu_yaw(msg.yaw)
                with self._lock:
                    self._snapshot = replace(
                        self._snapshot,
                        roll_rad=float(msg.roll),
                        pitch_rad=float(-msg.pitch),
                        yaw_enu_rad=yaw_enu,
                    )
            elif mtype == "GLOBAL_POSITION_INT":
                with self._lock:
                    self._snapshot = replace(
                        self._snapshot,
                        latitude_deg=msg.lat / 1e7,
                        longitude_deg=msg.lon / 1e7,
                        relative_alt_m=msg.relative_alt / 1000.0,
                    )
            elif mtype == "SYS_STATUS":
                with self._lock:
                    self._snapshot = replace(
                        self._snapshot,
                        battery_voltage_v=msg.voltage_battery / 1000.0,
                        battery_remaining_pct=float(msg.battery_remaining),
                    )
            elif mtype == "EXTENDED_SYS_STATE":
                on_ground = msg.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                with self._lock:
                    self._snapshot = replace(self._snapshot, land_detected=on_ground)
            elif mtype == "STATUSTEXT":
                text = str(msg.text)
                lower = text.lower()
                LOGGER.info("ArduCopter STATUSTEXT: %s", text)
                if self._on_statustext is not None:
                    self._on_statustext(text)
                with self._lock:
                    cur_fs = self._snapshot.failsafe_active
                    if "failsafe" in lower:
                        if "cleared" in lower:
                            cur_fs = False
                        elif self._snapshot.armed:
                            # Only flag active failsafe while armed; idle ground alerts must not poison future missions
                            cur_fs = True
                    self._snapshot = replace(
                        self._snapshot,
                        last_statustext=text,
                        failsafe_active=cur_fs,
                    )
            elif mtype == "COMMAND_ACK":
                if self._ack_cmd == msg.command:
                    self._ack_result = int(msg.result)
                    self._ack_event.set()

    def _update_from_heartbeat(self, msg) -> None:
        if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
            return
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        mode_id = int(msg.custom_mode)
        try:
            mode_name = ArduCopterMode(mode_id).name
        except ValueError:
            mode_name = f"MODE_{mode_id}"
        guided = mode_id == int(ArduCopterMode.GUIDED)
        with self._lock:
            self._snapshot = replace(
                self._snapshot,
                connected=True,
                armed=armed,
                guided=guided,
                flight_mode=mode_name,
                last_heartbeat_mono=time.monotonic(),
            )

    def _send_command_long(
        self,
        command: int,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
        ack_timeout_s: float = 3.0,
    ) -> int:
        if self._conn is None:
            raise RuntimeError("MAVLink connection is not open")
        self._ack_cmd = command
        self._ack_result = None
        self._ack_event.clear()
        with self._send_lock:
            self._conn.mav.command_long_send(
                self._conn.target_system,
                self._conn.target_component,
                command,
                0,
                p1,
                p2,
                p3,
                p4,
                p5,
                p6,
                p7,
            )
        if not self._ack_event.wait(timeout=ack_timeout_s):
            return -1
        return -1 if self._ack_result is None else self._ack_result

    def set_mode(self, mode: ArduCopterMode, timeout_s: float = 5.0) -> bool:
        validated = validate_requested_mode(mode)
        if self._conn is None:
            raise RuntimeError("MAVLink connection is not open")
        with self._send_lock:
            self._conn.mav.set_mode_send(
                self._conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                int(validated),
            )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.snapshot().flight_mode == validated.name:
                return True
            time.sleep(0.1)
        return False

    def clear_failsafe_flag(self) -> None:
        with self._lock:
            self._snapshot = replace(self._snapshot, failsafe_active=False)

    def arm_and_takeoff(self, altitude_m: float, timeout_s: float = 45.0) -> tuple[bool, str]:
        self.clear_failsafe_flag()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.snapshot().has_local_position:
                break
            time.sleep(0.1)
        if not self.snapshot().has_local_position:
            return False, "EKF local position not ready before timeout"

        if not self.set_mode(ArduCopterMode.GUIDED, timeout_s=5.0):
            return False, "Failed to switch ArduCopter to GUIDED mode"

        while time.monotonic() < deadline:
            res = self._send_command_long(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1.0,
                ack_timeout_s=1.0,
            )
            if self.snapshot().armed:
                break
            if res == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                for _ in range(15):
                    if self.snapshot().armed:
                        break
                    time.sleep(0.1)
                if self.snapshot().armed:
                    break
            time.sleep(0.25)

        if not self.snapshot().armed:
            return False, f"Arming failed ({self.snapshot().last_statustext})"

        self.clear_failsafe_flag()
        res = self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=float(altitude_m),
            ack_timeout_s=3.0,
        )
        if res != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return False, f"NAV_TAKEOFF rejected (result={res})"
        return True, f"Takeoff commanded to {altitude_m:.1f} m AGL"

    def send_enu_setpoint(
        self,
        control_mode: int,
        position_enu: EnuVec3,
        velocity_enu: EnuVec3,
        use_yaw: bool,
        yaw_enu_rad: float,
    ) -> None:
        if self._conn is None:
            raise RuntimeError("MAVLink connection is not open")
        pos_ned = enu_to_ned(position_enu)
        vel_ned = enu_to_ned(velocity_enu)
        yaw_ned = enu_yaw_to_ned_yaw(yaw_enu_rad) if use_yaw else 0.0
        type_mask = build_local_ned_type_mask(control_mode, use_yaw)
        time_boot_ms = int((time.monotonic() - self._boot_mono) * 1000.0) & 0xFFFFFFFF

        with self._send_lock:
            self._conn.mav.set_position_target_local_ned_send(
                time_boot_ms,
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                pos_ned.north,
                pos_ned.east,
                pos_ned.down,
                vel_ned.north,
                vel_ned.east,
                vel_ned.down,
                0.0,
                0.0,
                0.0,
                yaw_ned,
                0.0,
            )

    def set_servo(self, channel: int, pwm: int) -> tuple[bool, str]:
        res = self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            p1=float(channel),
            p2=float(pwm),
            ack_timeout_s=3.0,
        )
        if res != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return False, f"DO_SET_SERVO ch={channel} pwm={pwm} failed (result={res})"
        return True, f"DO_SET_SERVO ch={channel} pwm={pwm} accepted"

    def controlled_land(self) -> tuple[bool, str]:
        target_mode = abort_target_mode()
        ok = self.set_mode(target_mode, timeout_s=5.0)
        if not ok:
            return False, f"Failed to switch to {target_mode.name}"
        return True, f"Switched to {target_mode.name} (RTL forbidden by competition rule 9.2)"
