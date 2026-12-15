"""ROS 2 Mission FSM node orchestrating Mission 1 and Mission 2 over lise_flight_bridge."""

from __future__ import annotations

import math
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from lise_interfaces.msg import MissionStatus, SetpointCommand, TargetMap, VehicleState
from lise_interfaces.srv import AbortMission, ArmTakeoff, DropPayload, StartMission

from .field_geometry import load_field_config
from .mission_fsm import (
    ActionKind,
    FsmAction,
    MissionFsm,
    MissionParams,
    TelemetryInput,
    VisionInput,
)


class MissionFsmNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_fsm_node")

        default_field = str(
            Path(get_package_share_directory("lise_sim")) / "config" / "malatya_sim_field.yaml"
        )
        self.declare_parameter("field_yaml_path", default_field)
        self.declare_parameter("tick_rate_hz", 10.0)
        self.declare_parameter("m1_cruise_alt_m", 12.0)
        self.declare_parameter("m2_scan_alt_m", 18.0)
        self.declare_parameter("m2_drop_alt_m", 6.0)

        field_path = str(self.get_parameter("field_yaml_path").value)
        field = load_field_config(field_path)
        params = MissionParams(
            m1_cruise_alt_m=float(self.get_parameter("m1_cruise_alt_m").value),
            m2_scan_alt_m=float(self.get_parameter("m2_scan_alt_m").value),
            m2_drop_alt_m=float(self.get_parameter("m2_drop_alt_m").value),
        )
        self._fsm = MissionFsm(field=field, params=params)
        self._latest_state: VehicleState | None = None
        self._latest_tmap: TargetMap | None = None
        self._drop_in_flight = False

        self.create_subscription(VehicleState, "/flight/state", self._on_state, 10)
        self.create_subscription(TargetMap, "/vision/target_map", self._on_target_map, 10)

        self._sp_pub = self.create_publisher(SetpointCommand, "/flight/setpoint_cmd", 10)
        self._status_pub = self.create_publisher(MissionStatus, "/mission/status", 10)

        self._arm_cli = self.create_client(ArmTakeoff, "/flight/arm_takeoff")
        self._drop_cli = self.create_client(DropPayload, "/flight/drop_payload")
        self._abort_cli = self.create_client(AbortMission, "/flight/abort")

        self.create_service(StartMission, "/mission/start", self._on_start_mission)
        self.create_service(AbortMission, "/mission/abort", self._on_abort_mission)

        rate_hz = float(self.get_parameter("tick_rate_hz").value)
        self.create_timer(1.0 / max(rate_hz, 2.0), self._tick)
        self.get_logger().info(f"MissionFsmNode ready with field={field.name} ({field_path})")

    def _on_state(self, msg: VehicleState) -> None:
        self._latest_state = msg

    def _on_target_map(self, msg: TargetMap) -> None:
        self._latest_tmap = msg

    def _on_start_mission(self, req: StartMission.Request, res: StartMission.Response):
        if req.field_yaml_path:
            try:
                new_field = load_field_config(req.field_yaml_path)
                self._fsm = MissionFsm(field=new_field, params=self._fsm.params)
            except Exception as exc:
                res.success = False
                res.message = f"Invalid field YAML: {exc}"
                return res

        try:
            action = self._fsm.start(int(req.mission_id), now_s=time.monotonic())
        except ValueError as exc:
            res.success = False
            res.message = str(exc)
            return res

        self._latest_state = None
        self._dispatch_action(action)
        res.success = True
        res.message = self._fsm.status_message
        self.get_logger().info(f"StartMission({req.mission_id}) -> {res.message}")
        return res

    def _on_abort_mission(self, req: AbortMission.Request, res: AbortMission.Response):
        action = self._fsm.abort(req.reason or "operator_abort")
        self._dispatch_action(action)
        res.success = True
        res.message = self._fsm.status_message
        return res

    def _tick(self) -> None:
        now_s = time.monotonic()
        if self._latest_state is not None:
            st = self._latest_state
            tel = TelemetryInput(
                now_s=now_s,
                connected=bool(st.connected),
                armed=bool(st.armed),
                flight_mode=str(st.flight_mode),
                east=float(st.position_enu.x),
                north=float(st.position_enu.y),
                up=float(st.position_enu.z),
                vx=float(st.velocity_enu.x),
                vy=float(st.velocity_enu.y),
                vz=float(st.velocity_enu.z),
                failsafe_active=bool(st.failsafe_active),
            )
            tm = self._latest_tmap
            vis = VisionInput(
                blue_locked=bool(tm.blue_square_locked) if tm else False,
                blue_east=float(tm.blue_square_enu.x) if tm else 0.0,
                blue_north=float(tm.blue_square_enu.y) if tm else 0.0,
                red_locked=bool(tm.red_square_locked) if tm else False,
                red_east=float(tm.red_square_enu.x) if tm else 0.0,
                red_north=float(tm.red_square_enu.y) if tm else 0.0,
            )
            action = self._fsm.step(tel, vis)
            self._dispatch_action(action)

        self._publish_status(now_s)

    def _dispatch_action(self, action: FsmAction) -> None:
        if action.kind == ActionKind.NONE:
            return
        if action.kind == ActionKind.TAKEOFF:
            if self._arm_cli.service_is_ready():
                fut = self._arm_cli.call_async(ArmTakeoff.Request(altitude_m=float(action.takeoff_alt_m)))
                fut.add_done_callback(self._on_takeoff_done)
            else:
                self.get_logger().error("/flight/arm_takeoff service unavailable")
        elif action.kind == ActionKind.GOTO and action.target_wp is not None:
            cmd = SetpointCommand()
            cmd.control_mode = SetpointCommand.MODE_POSITION
            cmd.position_enu.x = float(action.target_wp.x)
            cmd.position_enu.y = float(action.target_wp.y)
            cmd.position_enu.z = float(action.target_wp.z)
            cmd.use_yaw = False
            self._sp_pub.publish(cmd)
        elif action.kind == ActionKind.DROP_PAYLOAD and action.drop_slot is not None:
            if not self._drop_in_flight and self._drop_cli.service_is_ready():
                self._drop_in_flight = True
                slot = action.drop_slot
                fut = self._drop_cli.call_async(DropPayload.Request(slot=int(slot)))
                fut.add_done_callback(lambda f, s=slot: self._on_drop_done(f, s))
        elif action.kind == ActionKind.LAND:
            if self._abort_cli.service_is_ready():
                self._abort_cli.call_async(AbortMission.Request(reason=action.reason or "land"))

    def _on_takeoff_done(self, fut) -> None:
        try:
            res = fut.result()
            if not res.success:
                self.get_logger().error(f"Takeoff failed: {res.message}")
                self._fsm.abort(f"takeoff_failed: {res.message}")
        except Exception as exc:
            self.get_logger().error(f"Takeoff call exception: {exc}")

    def _on_drop_done(self, fut, slot) -> None:
        self._drop_in_flight = False
        try:
            res = fut.result()
            self._fsm.notify_drop_result(slot, bool(res.success), now_s=time.monotonic())
            self.get_logger().info(f"DropPayload({slot.name}) -> {res.success}: {res.message}")
        except Exception as exc:
            self.get_logger().error(f"DropPayload call exception: {exc}")
            self._fsm.notify_drop_result(slot, False, now_s=time.monotonic())

    def _publish_status(self, now_s: float) -> None:
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mission_id = int(self._fsm.mission_id)
        msg.state = self._fsm.state.value
        msg.elapsed_s = float(self._fsm.elapsed_s(now_s))
        msg.lap = int(self._fsm.lap)
        msg.vision_enabled = bool(self._fsm.vision_enabled)
        msg.red_payload_dropped = bool(self._fsm.red_payload_dropped)
        msg.blue_payload_dropped = bool(self._fsm.blue_payload_dropped)
        clr = self._fsm.min_pole_clearance_m
        msg.min_pole_clearance_m = float(clr if math.isfinite(clr) else -1.0)
        msg.message = self._fsm.status_message
        self._status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
