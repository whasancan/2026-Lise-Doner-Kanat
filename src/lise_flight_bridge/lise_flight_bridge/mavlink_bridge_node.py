"""ROS 2 node wrapping ArduCopterClient behind clean ENU interfaces."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Point
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty

from lise_interfaces.msg import SetpointCommand, VehicleState
from lise_interfaces.srv import AbortMission, ArmTakeoff, DropPayload

from .domain import PayloadBay, PayloadSlot, SLOT_SPECS
from .frames import EnuVec3
from .mavlink_client import ArduCopterClient


class MavlinkBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("mavlink_bridge_node")

        self.declare_parameter("connection_url", "tcp:127.0.0.1:5760")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("sim_mode", True)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("min_takeoff_alt_m", 2.0)
        self.declare_parameter("max_takeoff_alt_m", 120.0)

        url = str(self.get_parameter("connection_url").value)
        baud = int(self.get_parameter("baud").value)
        self._sim_mode = bool(self.get_parameter("sim_mode").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self._min_alt = float(self.get_parameter("min_takeoff_alt_m").value)
        self._max_alt = float(self.get_parameter("max_takeoff_alt_m").value)

        self._bay = PayloadBay()
        self._client = ArduCopterClient(
            connection_url=url,
            baud=baud,
            on_statustext=lambda txt: self.get_logger().info(f"[AP] {txt}"),
        )
        self.get_logger().info(f"Connecting to ArduCopter at {url} (sim_mode={self._sim_mode})...")
        self._client.connect(timeout_s=30.0)
        self.get_logger().info("Connected to ArduCopter MAVLink")

        self._cb_group = ReentrantCallbackGroup()
        self._state_pub = self.create_publisher(VehicleState, "/flight/state", 10)
        self._detach_pubs: dict[PayloadSlot, object] = {}
        if self._sim_mode:
            for slot, spec in SLOT_SPECS.items():
                self._detach_pubs[slot] = self.create_publisher(Empty, spec.sim_detach_topic, 10)

        self.create_subscription(
            SetpointCommand, "/flight/setpoint_cmd", self._on_setpoint, 10, callback_group=self._cb_group
        )
        self.create_service(
            ArmTakeoff, "/flight/arm_takeoff", self._on_arm_takeoff, callback_group=self._cb_group
        )
        self.create_service(
            AbortMission, "/flight/abort", self._on_abort, callback_group=self._cb_group
        )
        self.create_service(
            DropPayload, "/flight/drop_payload", self._on_drop_payload, callback_group=self._cb_group
        )

        self.create_timer(1.0 / max(rate_hz, 1.0), self._publish_state, callback_group=self._cb_group)

    def _publish_state(self) -> None:
        snap = self._client.snapshot()
        msg = VehicleState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map_enu"
        msg.connected = snap.connected
        msg.armed = snap.armed
        msg.guided = snap.guided
        msg.land_detected = snap.land_detected
        msg.failsafe_active = snap.failsafe_active
        msg.flight_mode = snap.flight_mode
        msg.position_enu.x = float(snap.position_enu.east)
        msg.position_enu.y = float(snap.position_enu.north)
        msg.position_enu.z = float(snap.position_enu.up)
        msg.velocity_enu.x = float(snap.velocity_enu.east)
        msg.velocity_enu.y = float(snap.velocity_enu.north)
        msg.velocity_enu.z = float(snap.velocity_enu.up)
        msg.roll_rad = float(snap.roll_rad)
        msg.pitch_rad = float(snap.pitch_rad)
        msg.yaw_enu_rad = float(snap.yaw_enu_rad)
        msg.latitude_deg = float(snap.latitude_deg)
        msg.longitude_deg = float(snap.longitude_deg)
        msg.relative_alt_m = float(snap.relative_alt_m)
        msg.battery_voltage_v = float(snap.battery_voltage_v)
        msg.battery_remaining_pct = float(snap.battery_remaining_pct)
        self._state_pub.publish(msg)

    def _on_setpoint(self, msg: SetpointCommand) -> None:
        if msg.position_enu.z > self._max_alt:
            self.get_logger().warning(
                f"Setpoint altitude {msg.position_enu.z:.1f} m exceeds AGL limit {self._max_alt:.1f} m"
            )
            return
        try:
            self._client.send_enu_setpoint(
                control_mode=int(msg.control_mode),
                position_enu=EnuVec3(msg.position_enu.x, msg.position_enu.y, msg.position_enu.z),
                velocity_enu=EnuVec3(msg.velocity_enu.x, msg.velocity_enu.y, msg.velocity_enu.z),
                use_yaw=bool(msg.use_yaw),
                yaw_enu_rad=float(msg.yaw_enu_rad),
            )
        except Exception as exc:
            self.get_logger().error(f"Setpoint rejected: {exc}")

    def _on_arm_takeoff(self, req: ArmTakeoff.Request, res: ArmTakeoff.Response):
        if req.altitude_m < self._min_alt or req.altitude_m > self._max_alt:
            res.success = False
            res.message = (
                f"Takeoff altitude {req.altitude_m:.1f} m outside [{self._min_alt}, {self._max_alt}] m"
            )
            return res
        ok, message = self._client.arm_and_takeoff(float(req.altitude_m))
        res.success = ok
        res.message = message
        self.get_logger().info(f"ArmTakeoff({req.altitude_m:.1f} m) -> {ok}: {message}")
        return res

    def _on_abort(self, req: AbortMission.Request, res: AbortMission.Response):
        self.get_logger().warning(f"Abort requested: {req.reason}")
        ok, message = self._client.controlled_land()
        res.success = ok
        res.message = message
        return res

    def _on_drop_payload(self, req: DropPayload.Request, res: DropPayload.Response):
        try:
            slot = PayloadSlot(int(req.slot))
        except ValueError:
            res.success = False
            res.message = f"Invalid payload slot: {req.slot}"
            return res

        if self._bay.is_dropped(slot):
            res.success = False
            res.message = f"Payload slot {slot.name} already released"
            return res

        spec = SLOT_SPECS[slot]
        ok, message = self._client.set_servo(spec.channel, spec.open_pwm)
        if not ok:
            res.success = False
            res.message = message
            return res

        self._bay.release(slot)
        if self._sim_mode and slot in self._detach_pubs:
            self._detach_pubs[slot].publish(Empty())

        snap = self._client.snapshot()
        res.success = True
        res.release_enu = Point(
            x=float(snap.position_enu.east),
            y=float(snap.position_enu.north),
            z=float(snap.position_enu.up),
        )
        res.message = f"Released {slot.name} on servo ch={spec.channel}"
        self.get_logger().info(res.message)
        return res

    def destroy_node(self) -> bool:
        self._client.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MavlinkBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
