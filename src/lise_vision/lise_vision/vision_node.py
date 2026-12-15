"""ROS 2 vision node publishing detections, fused target map, and live judge-proof annotated video."""

from __future__ import annotations

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from lise_interfaces.msg import MissionStatus, TargetDetection, TargetMap, VehicleState

from .ground_projector import CameraIntrinsics, VehiclePoseEnu, project_pixel_to_ground_enu
from .square_detector import DetectedTargetKind, detect_squares_bgr
from .target_tracker import TargetTracker


class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_node")

        self.declare_parameter("camera_topic", "/lise/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/lise/camera/camera_info")
        self.declare_parameter("default_hfov_rad", 1.3962634)
        self.declare_parameter("min_confirmations", 4)
        self.declare_parameter("require_mission_gate", True)
        self.declare_parameter("scan_x_min", 55.0)
        self.declare_parameter("scan_x_max", 155.0)
        self.declare_parameter("scan_y_min", 25.0)
        self.declare_parameter("scan_y_max", 55.0)

        cam_topic = str(self.get_parameter("camera_topic").value)
        info_topic = str(self.get_parameter("camera_info_topic").value)
        self._default_hfov = float(self.get_parameter("default_hfov_rad").value)
        self._require_gate = bool(self.get_parameter("require_mission_gate").value)
        self._scan_bounds = (
            float(self.get_parameter("scan_x_min").value),
            float(self.get_parameter("scan_x_max").value),
            float(self.get_parameter("scan_y_min").value),
            float(self.get_parameter("scan_y_max").value),
        )

        self._bridge = CvBridge()
        self._intrinsics: CameraIntrinsics | None = None
        self._pose: VehiclePoseEnu | None = None
        self._vision_enabled = not self._require_gate
        self._tracker = TargetTracker(
            min_confirmations=int(self.get_parameter("min_confirmations").value)
        )

        self.create_subscription(CameraInfo, info_topic, self._on_camera_info, 10)
        self.create_subscription(Image, cam_topic, self._on_image, 10)
        self.create_subscription(VehicleState, "/flight/state", self._on_state, 10)
        self.create_subscription(MissionStatus, "/mission/status", self._on_mission_status, 10)

        self._det_pub = self.create_publisher(TargetDetection, "/vision/detections", 10)
        self._map_pub = self.create_publisher(TargetMap, "/vision/target_map", 10)
        self._annot_pub = self.create_publisher(Image, "/vision/annotated_image", 10)
        self.get_logger().info(f"VisionNode listening on {cam_topic}")

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0 and msg.k[4] > 1.0:
            self._intrinsics = CameraIntrinsics(
                width=int(msg.width),
                height=int(msg.height),
                fx=float(msg.k[0]),
                fy=float(msg.k[4]),
                cx=float(msg.k[2]),
                cy=float(msg.k[5]),
            )

    def _on_state(self, msg: VehicleState) -> None:
        self._pose = VehiclePoseEnu(
            east=float(msg.position_enu.x),
            north=float(msg.position_enu.y),
            up=float(msg.position_enu.z),
            roll_rad=float(msg.roll_rad),
            pitch_rad=float(msg.pitch_rad),
            yaw_enu_rad=float(msg.yaw_enu_rad),
        )

    def _on_mission_status(self, msg: MissionStatus) -> None:
        if msg.state == "IDLE":
            self._tracker.reset()
        if self._require_gate:
            self._vision_enabled = bool(msg.vision_enabled)

    def _in_scan_zone(self, east: float, north: float) -> bool:
        x_min, x_max, y_min, y_max = self._scan_bounds
        return (x_min - 2.0) <= east <= (x_max + 2.0) and (y_min - 2.0) <= north <= (y_max + 2.0)

    def _on_image(self, msg: Image) -> None:
        bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]
        intr = self._intrinsics or CameraIntrinsics.from_hfov(w, h, self._default_hfov)
        annotated = bgr.copy()

        alt = self._pose.up if self._pose is not None else 0.0
        gate_label = "VISION: ACTIVE" if self._vision_enabled else "VISION: GATED (WAIT POLE 2)"
        cv2.putText(
            annotated,
            f"{gate_label} | ALT={alt:.1f}m",
            (16, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0) if self._vision_enabled else (0, 200, 255),
            2,
        )

        if self._vision_enabled and self._pose is not None and alt > 2.0:
            candidates = detect_squares_bgr(bgr, altitude_m=alt, focal_length_px=intr.fx)
            for cand in candidates:
                world = project_pixel_to_ground_enu(cand.center_u, cand.center_v, intr, self._pose)
                if world is None:
                    continue
                east, north = world
                if not self._in_scan_zone(east, north):
                    continue

                tracked = self._tracker.update(cand.kind, east, north, cand.confidence)

                det = TargetDetection()
                det.header = msg.header
                det.target_type = int(cand.kind)
                det.confidence = float(cand.confidence)
                det.pixel_u = float(cand.center_u)
                det.pixel_v = float(cand.center_v)
                det.estimated_side_m = float(cand.estimated_side_m)
                det.world_enu.x = float(tracked.east)
                det.world_enu.y = float(tracked.north)
                det.world_enu.z = 0.0
                det.locked = bool(tracked.locked)
                self._det_pub.publish(det)

                bx, by, bw, bh = cand.bbox_xywh
                color = (255, 160, 0) if cand.kind == DetectedTargetKind.BLUE_SQUARE_2X2 else (0, 60, 255)
                tag = "MAVI 2x2 [KIRMIZI YUK]" if cand.kind == DetectedTargetKind.BLUE_SQUARE_2X2 else "KIRMIZI 1x1 [MAVI YUK]"
                lock_txt = "LOCKED" if tracked.locked else f"TRACK {tracked.observations}"
                cv2.rectangle(annotated, (bx, by), (bx + bw, by + bh), color, 3)
                cv2.circle(annotated, (int(cand.center_u), int(cand.center_v)), 5, (0, 255, 255), -1)
                cv2.putText(
                    annotated,
                    f"{tag} {lock_txt} ({tracked.east:.1f},{tracked.north:.1f}) {cand.estimated_side_m:.2f}m",
                    (max(8, bx), max(24, by - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (255, 255, 255),
                    2,
                )

        self._publish_target_map(msg.header)
        out_img = self._bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        out_img.header = msg.header
        self._annot_pub.publish(out_img)

    def _publish_target_map(self, header) -> None:
        tmap = TargetMap()
        tmap.header = header
        blue = self._tracker.get(DetectedTargetKind.BLUE_SQUARE_2X2)
        if blue is not None and blue.locked:
            tmap.blue_square_locked = True
            tmap.blue_square_enu.x = float(blue.east)
            tmap.blue_square_enu.y = float(blue.north)
            tmap.blue_square_confidence = float(blue.confidence)
        red = self._tracker.get(DetectedTargetKind.RED_SQUARE_1X1)
        if red is not None and red.locked:
            tmap.red_square_locked = True
            tmap.red_square_enu.x = float(red.east)
            tmap.red_square_enu.y = float(red.north)
            tmap.red_square_confidence = float(red.confidence)
        self._map_pub.publish(tmap)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
