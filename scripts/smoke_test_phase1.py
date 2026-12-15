#!/usr/bin/env python3
"""End-to-end Phase 1 smoke test on Gazebo Harmonic + ArduCopter SITL + mavlink_bridge_node."""

from __future__ import annotations

import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image

from lise_interfaces.msg import SetpointCommand, VehicleState
from lise_interfaces.srv import AbortMission, ArmTakeoff, DropPayload


class Phase1SmokeTester(Node):
    def __init__(self) -> None:
        super().__init__("phase1_smoke_tester")
        self.state: VehicleState | None = None
        self.camera_frames = 0
        self.camera_shape = (0, 0)
        self.red_odom: Odometry | None = None
        self.blue_odom: Odometry | None = None

        self.create_subscription(VehicleState, "/flight/state", self._on_state, 10)
        self.create_subscription(Image, "/lise/camera/image_raw", self._on_cam, 10)
        self.create_subscription(Odometry, "/lise/payload_red/odom", self._on_red, 10)
        self.create_subscription(Odometry, "/lise/payload_blue/odom", self._on_blue, 10)

        self.sp_pub = self.create_publisher(SetpointCommand, "/flight/setpoint_cmd", 10)
        self.arm_cli = self.create_client(ArmTakeoff, "/flight/arm_takeoff")
        self.drop_cli = self.create_client(DropPayload, "/flight/drop_payload")
        self.abort_cli = self.create_client(AbortMission, "/flight/abort")

    def _on_state(self, msg: VehicleState) -> None:
        self.state = msg

    def _on_cam(self, msg: Image) -> None:
        self.camera_frames += 1
        self.camera_shape = (msg.width, msg.height)

    def _on_red(self, msg: Odometry) -> None:
        self.red_odom = msg

    def _on_blue(self, msg: Odometry) -> None:
        self.blue_odom = msg

    def spin_until(self, predicate, timeout_s: float, desc: str) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise AssertionError(f"Timeout ({timeout_s}s) waiting for: {desc}")

    def call_service(self, client, req, timeout_s: float = 50.0):
        assert client.wait_for_service(timeout_sec=15.0), f"Service unavailable: {client.srv_name}"
        fut = client.call_async(req)
        self.spin_until(fut.done, timeout_s=timeout_s, desc=f"service {client.srv_name}")
        return fut.result()

    def goto_enu(self, x: float, y: float, z: float, tol_m: float = 1.5, timeout_s: float = 25.0) -> None:
        deadline = time.monotonic() + timeout_s
        cmd = SetpointCommand()
        cmd.control_mode = SetpointCommand.MODE_POSITION
        cmd.position_enu.x = x
        cmd.position_enu.y = y
        cmd.position_enu.z = z
        cmd.use_yaw = False
        while time.monotonic() < deadline:
            self.sp_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state is not None:
                p = self.state.position_enu
                if math.dist((p.x, p.y, p.z), (x, y, z)) <= tol_m:
                    return
        p = self.state.position_enu if self.state else None
        raise AssertionError(f"Failed to reach ENU ({x}, {y}, {z}); last pos={p}")


def main() -> int:
    rclpy.init()
    node = Phase1SmokeTester()
    try:
        # 1. Verify bridge telemetry, camera stream, and payload odometry
        node.spin_until(
            lambda: node.state is not None and node.state.connected,
            timeout_s=25.0,
            desc="connected /flight/state",
        )
        node.spin_until(
            lambda: node.camera_frames >= 2 and node.red_odom is not None and node.blue_odom is not None,
            timeout_s=20.0,
            desc="camera + payload odometry from ros_gz_bridge",
        )
        print(f"[PASS] Camera live: {node.camera_shape[0]}x{node.camera_shape[1]} ({node.camera_frames} frames)")

        # 2. Arm and takeoff to 6.0 m AGL
        res = node.call_service(node.arm_cli, ArmTakeoff.Request(altitude_m=6.0), timeout_s=55.0)
        assert res.success, f"ArmTakeoff failed: {res.message}"
        node.spin_until(
            lambda: node.state is not None and node.state.position_enu.z >= 5.2,
            timeout_s=25.0,
            desc="climb to >= 5.2 m AGL",
        )
        assert node.red_odom.pose.pose.position.z >= 4.5, (
            f"Red payload did not lift with drone: z={node.red_odom.pose.pose.position.z:.2f}"
        )
        assert node.blue_odom.pose.pose.position.z >= 4.5, (
            f"Blue payload did not lift with drone: z={node.blue_odom.pose.pose.position.z:.2f}"
        )
        print(
            f"[PASS] Takeoff OK: drone_z={node.state.position_enu.z:.2f}m "
            f"red_z={node.red_odom.pose.pose.position.z:.2f}m blue_z={node.blue_odom.pose.pose.position.z:.2f}m"
        )

        # 3. Move in ENU to (10, 5, 6) and release RED payload
        node.goto_enu(10.0, 5.0, 6.0)
        p1 = node.state.position_enu
        print(f"[PASS] Reached waypoint 1: ENU=({p1.x:.2f}, {p1.y:.2f}, {p1.z:.2f})")

        drop_red = node.call_service(
            node.drop_cli, DropPayload.Request(slot=DropPayload.Request.SLOT_RED_PAYLOAD)
        )
        assert drop_red.success, f"Red drop failed: {drop_red.message}"
        node.spin_until(
            lambda: node.red_odom.pose.pose.position.z < 0.30,
            timeout_s=8.0,
            desc="red payload to hit ground",
        )
        assert node.blue_odom.pose.pose.position.z >= 4.5, (
            f"Blue payload unexpectedly detached: z={node.blue_odom.pose.pose.position.z:.2f}"
        )
        rp = node.red_odom.pose.pose.position
        print(f"[PASS] Red payload dropped & landed at ({rp.x:.2f}, {rp.y:.2f}, {rp.z:.2f}); blue still airborne")

        # 4. Duplicate drop must be rejected
        dup_red = node.call_service(
            node.drop_cli, DropPayload.Request(slot=DropPayload.Request.SLOT_RED_PAYLOAD)
        )
        assert not dup_red.success, "Duplicate red drop unexpectedly succeeded"
        print(f"[PASS] Duplicate drop rejected: {dup_red.message}")

        # 5. Move to (16, 5, 6) and release BLUE payload
        node.goto_enu(16.0, 5.0, 6.0)
        drop_blue = node.call_service(
            node.drop_cli, DropPayload.Request(slot=DropPayload.Request.SLOT_BLUE_PAYLOAD)
        )
        assert drop_blue.success, f"Blue drop failed: {drop_blue.message}"
        node.spin_until(
            lambda: node.blue_odom.pose.pose.position.z < 0.30,
            timeout_s=8.0,
            desc="blue payload to hit ground",
        )
        bp = node.blue_odom.pose.pose.position
        sep = math.hypot(bp.x - rp.x, bp.y - rp.y)
        assert sep >= 3.0, f"Payloads landed too close together: sep={sep:.2f} m"
        print(f"[PASS] Blue payload dropped & landed at ({bp.x:.2f}, {bp.y:.2f}, {bp.z:.2f}) (sep={sep:.2f}m)")

        # 6. Controlled LAND (never RTL) and disarm
        abort_res = node.call_service(
            node.abort_cli, AbortMission.Request(reason="smoke_test_complete")
        )
        assert abort_res.success, f"Abort/LAND failed: {abort_res.message}"
        node.spin_until(
            lambda: node.state.flight_mode == "LAND",
            timeout_s=5.0,
            desc="LAND flight mode",
        )
        node.spin_until(
            lambda: (not node.state.armed) and node.state.position_enu.z < 0.4,
            timeout_s=30.0,
            desc="touchdown and disarm",
        )
        print(
            f"[PASS] Controlled LAND & disarm complete: mode={node.state.flight_mode} "
            f"armed={node.state.armed} z={node.state.position_enu.z:.2f}m"
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
