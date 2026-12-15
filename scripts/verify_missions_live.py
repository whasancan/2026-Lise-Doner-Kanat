#!/usr/bin/env python3
"""Headless end-to-end live verifier for Mission 1 or Mission 2 against Gazebo + ArduCopter SITL."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from lise_interfaces.msg import MissionStatus, TargetMap, VehicleState
from lise_interfaces.srv import StartMission


class LiveMissionVerifier(Node):
    def __init__(self) -> None:
        super().__init__("live_mission_verifier")
        self.state: VehicleState | None = None
        self.status: MissionStatus | None = None
        self.tmap: TargetMap | None = None
        self.red_odom: Odometry | None = None
        self.blue_odom: Odometry | None = None
        self.max_east = -1e9
        self.min_east_near_p1 = 1e9
        self.min_pole1_dist = 1e9
        self.min_pole2_dist = 1e9
        self.finish_crossed_after_laps = False
        self.saw_lap1 = False
        self.saw_lap2 = False
        self.vision_gated_before_p2 = True

        self.create_subscription(VehicleState, "/flight/state", self._on_state, 10)
        self.create_subscription(MissionStatus, "/mission/status", self._on_status, 10)
        self.create_subscription(TargetMap, "/vision/target_map", self._on_tmap, 10)
        self.create_subscription(Odometry, "/lise/payload_red/odom", self._on_red, 10)
        self.create_subscription(Odometry, "/lise/payload_blue/odom", self._on_blue, 10)
        self.start_cli = self.create_client(StartMission, "/mission/start")

    def _on_state(self, msg: VehicleState) -> None:
        self.state = msg
        if msg.position_enu.z > 2.0:
            x, y = msg.position_enu.x, msg.position_enu.y
            self.max_east = max(self.max_east, x)
            if y > 5.0:
                self.min_east_near_p1 = min(self.min_east_near_p1, x)
            self.min_pole1_dist = min(self.min_pole1_dist, math.hypot(x - 30.0, y - 15.0))
            self.min_pole2_dist = min(self.min_pole2_dist, math.hypot(x - 180.0, y - 15.0))
            if self.saw_lap2 and x < 0.0:
                self.finish_crossed_after_laps = True

    def _on_status(self, msg: MissionStatus) -> None:
        self.status = msg
        if msg.lap == 1:
            self.saw_lap1 = True
        if msg.lap == 2:
            self.saw_lap2 = True
        if msg.state == "M2_ROUND_POLE2" and msg.vision_enabled:
            self.vision_gated_before_p2 = False

    def _on_tmap(self, msg: TargetMap) -> None:
        self.tmap = msg

    def _on_red(self, msg: Odometry) -> None:
        self.red_odom = msg

    def _on_blue(self, msg: Odometry) -> None:
        self.blue_odom = msg


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mission", type=int, choices=[1, 2], required=True)
    parser.add_argument("--timeout", type=float, default=320.0)
    args = parser.parse_args()

    rclpy.init()
    node = LiveMissionVerifier()
    try:
        assert node.start_cli.wait_for_service(timeout_sec=20.0), "/mission/start unavailable"
        t_wait = time.monotonic()
        while time.monotonic() - t_wait < 25.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.state is not None and node.state.connected:
                break
        assert node.state is not None and node.state.connected, "Vehicle not connected"

        fut = node.start_cli.call_async(StartMission.Request(mission_id=args.mission, field_yaml_path=""))
        while not fut.done():
            rclpy.spin_once(node, timeout_sec=0.1)
        res = fut.result()
        assert res.success, f"StartMission failed: {res.message}"
        print(f"[START] Mission {args.mission}: {res.message}", flush=True)

        last_state = ""
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.status is not None and node.status.state != last_state:
                last_state = node.status.state
                print(
                    f"[STATE t={node.status.elapsed_s:5.1f}s] {last_state} "
                    f"(lap={node.status.lap}, vis={node.status.vision_enabled}, "
                    f"red_drop={node.status.red_payload_dropped}, blue_drop={node.status.blue_payload_dropped})",
                    flush=True,
                )
            if node.status is not None and node.status.state in ("COMPLETE", "ABORTED"):
                break

        assert node.status is not None and node.status.state == "COMPLETE", (
            f"Mission {args.mission} did not finish cleanly: {node.status.state if node.status else 'NONE'}"
        )

        if args.mission == 1:
            assert node.saw_lap1 and node.saw_lap2, "Did not complete both laps"
            assert node.max_east > 188.0, f"Did not round Pole 2 outside: max_east={node.max_east:.2f}"
            assert node.min_east_near_p1 < 22.0, f"Did not round Pole 1 outside: min_east={node.min_east_near_p1:.2f}"
            assert node.min_pole1_dist > 5.0 and node.min_pole2_dist > 5.0, (
                f"Pole clearance too tight: p1={node.min_pole1_dist:.2f}m p2={node.min_pole2_dist:.2f}m"
            )
            assert node.finish_crossed_after_laps, "Finish line not crossed after Lap 2"
            print(
                f"[PASS] MISSION 1 COMPLETE in {node.status.elapsed_s:.1f}s | "
                f"max_E={node.max_east:.1f}m min_E_P1={node.min_east_near_p1:.1f}m | "
                f"min_clear P1={node.min_pole1_dist:.1f}m P2={node.min_pole2_dist:.1f}m"
            )
        else:
            assert node.vision_gated_before_p2, "Vision enabled before Pole 2 outside pass!"
            assert node.max_east > 188.0, f"Did not round Pole 2 outside: max_east={node.max_east:.2f}"
            assert node.status.red_payload_dropped and node.status.blue_payload_dropped, (
                f"Payloads not both dropped: red={node.status.red_payload_dropped}, blue={node.status.blue_payload_dropped}"
            )
            assert node.red_odom is not None and node.blue_odom is not None
            rp = node.red_odom.pose.pose.position
            bp = node.blue_odom.pose.pose.position
            # Default malatya_field targets: Blue 2x2 at (90, 33) -> RED payload; Red 1x1 at (122, 33) -> BLUE payload
            d_blue_sq = math.hypot(rp.x - 90.0, rp.y - 33.0)
            d_red_sq = math.hypot(bp.x - 122.0, bp.y - 33.0)
            assert rp.z < 0.3 and bp.z < 0.3, f"Payloads not on ground: red_z={rp.z:.2f} blue_z={bp.z:.2f}"
            assert d_blue_sq <= 10.0, f"Red payload outside 10m of Blue 2x2 target: {d_blue_sq:.2f}m"
            assert d_red_sq <= 10.0, f"Blue payload outside 10m of Red 1x1 target: {d_red_sq:.2f}m"
            print(
                f"[PASS] MISSION 2 COMPLETE in {node.status.elapsed_s:.1f}s | "
                f"RedPayload->Blue2x2 err={d_blue_sq:.2f}m (pos={rp.x:.2f},{rp.y:.2f}) | "
                f"BluePayload->Red1x1 err={d_red_sq:.2f}m (pos={bp.x:.2f},{bp.y:.2f})"
            )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
