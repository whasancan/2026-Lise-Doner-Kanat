"""PyQt5 Ground Control Station node for Liseler Arasi Doner Kanat."""

from __future__ import annotations

import math
import os
import signal
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)
from rclpy.node import Node
from sensor_msgs.msg import Image

from lise_interfaces.msg import MissionStatus, TargetMap, VehicleState
from lise_interfaces.srv import AbortMission, StartMission
from lise_mission.field_geometry import load_field_config

from .field_map_widget import FieldMapWidget


def _rgb_to_pixmap(rgb: np.ndarray, max_w: int, max_h: int) -> QPixmap:
    h, w, ch = rgb.shape
    qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
    return QPixmap.fromImage(qimg).scaled(max_w, max_h, Qt.KeepAspectRatio, Qt.SmoothTransformation)


def _image_msg_to_rgb(msg: Image) -> np.ndarray | None:
    if msg.height == 0 or msg.width == 0:
        return None
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == "bgr8":
        return np.ascontiguousarray(buf.reshape((msg.height, msg.width, 3))[:, :, ::-1])
    if msg.encoding == "rgb8":
        return np.ascontiguousarray(buf.reshape((msg.height, msg.width, 3)))
    return None


class GcsRosClient(Node):
    def __init__(self) -> None:
        super().__init__("gcs_node")
        self.state: VehicleState | None = None
        self.status: MissionStatus | None = None
        self.target_map: TargetMap | None = None
        self.latest_rgb: np.ndarray | None = None

        self.create_subscription(VehicleState, "/flight/state", self._on_state, 10)
        self.create_subscription(MissionStatus, "/mission/status", self._on_status, 10)
        self.create_subscription(TargetMap, "/vision/target_map", self._on_tmap, 10)
        self.create_subscription(Image, "/vision/annotated_image", self._on_image, 5)

        self.start_cli = self.create_client(StartMission, "/mission/start")
        self.abort_cli = self.create_client(AbortMission, "/mission/abort")

    def _on_state(self, msg: VehicleState) -> None:
        self.state = msg

    def _on_status(self, msg: MissionStatus) -> None:
        self.status = msg

    def _on_tmap(self, msg: TargetMap) -> None:
        self.target_map = msg

    def _on_image(self, msg: Image) -> None:
        rgb = _image_msg_to_rgb(msg)
        if rgb is not None:
            self.latest_rgb = rgb


class GcsMainWindow(QMainWindow):
    def __init__(self, ros_node: GcsRosClient, field_yaml: Path) -> None:
        super().__init__()
        self._ros = ros_node
        self._field_yaml = field_yaml
        self._field = load_field_config(field_yaml)
        self._blue_proof_captured = False
        self._red_proof_captured = False

        self.setWindowTitle("TEKNOFEST Liseler Arasi Doner Kanat - YKI (ArduPilot)")
        self.resize(1380, 820)

        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QHBoxLayout(root)

        # Left column: Live judge-proof camera + frozen proof snapshots
        left_col = QVBoxLayout()
        cam_box = QGroupBox("Anlik Etiketlenmis Kamera (Hakem Kanit Ekrani)")
        cam_lay = QVBoxLayout(cam_box)
        self._cam_label = QLabel("Kamera akisi bekleniyor (/vision/annotated_image)...")
        self._cam_label.setAlignment(Qt.AlignCenter)
        self._cam_label.setMinimumSize(640, 480)
        self._cam_label.setStyleSheet("background-color: #111; color: #ddd;")
        cam_lay.addWidget(self._cam_label)
        left_col.addWidget(cam_box, 3)

        proof_row = QHBoxLayout()
        self._blue_proof_lbl = QLabel("Mavi 2x2 Kare Kaniti: Bekleniyor")
        self._blue_proof_lbl.setAlignment(Qt.AlignCenter)
        self._blue_proof_lbl.setMinimumSize(300, 170)
        self._blue_proof_lbl.setStyleSheet("background-color: #162238; color: #9cf; border: 1px solid #36f;")
        self._red_proof_lbl = QLabel("Kirmizi 1x1 Kare Kaniti: Bekleniyor")
        self._red_proof_lbl.setAlignment(Qt.AlignCenter)
        self._red_proof_lbl.setMinimumSize(300, 170)
        self._red_proof_lbl.setStyleSheet("background-color: #381616; color: #f99; border: 1px solid #f33;")
        proof_row.addWidget(self._blue_proof_lbl)
        proof_row.addWidget(self._red_proof_lbl)
        left_col.addLayout(proof_row, 1)
        main_layout.addLayout(left_col, 3)

        # Right column: 2D map, telemetry, controls, quick field editor
        right_col = QVBoxLayout()
        map_box = QGroupBox("2D Saha Haritasi (200x300 m, Direkler 150 m, Tarama 30x100 m)")
        map_lay = QVBoxLayout(map_box)
        self._map = FieldMapWidget(self._field)
        map_lay.addWidget(self._map)
        right_col.addWidget(map_box, 3)

        self._telem_lbl = QLabel("Telemetri bekleniyor...")
        self._telem_lbl.setStyleSheet("font-family: monospace; font-size: 13px; padding: 6px; background: #1e1e1e; color: #eee;")
        right_col.addWidget(self._telem_lbl)

        btn_row = QHBoxLayout()
        btn_m1 = QPushButton("Gorev 1 Baslat (2 Tur Sonsuz)")
        btn_m1.clicked.connect(lambda: self._start_mission(1))
        btn_m2 = QPushButton("Gorev 2 Baslat (Tarama + Yuk)")
        btn_m2.clicked.connect(lambda: self._start_mission(2))
        btn_abort = QPushButton("ACIL INIS (LAND - RTL YOK)")
        btn_abort.setStyleSheet("background-color: #b71c1c; color: white; font-weight: bold;")
        btn_abort.clicked.connect(self._abort_mission)
        btn_row.addWidget(btn_m1)
        btn_row.addWidget(btn_m2)
        btn_row.addWidget(btn_abort)
        right_col.addLayout(btn_row)

        # Quick field coordinate editor for 8-min preflight prep
        edit_box = QGroupBox("Hizli Saha Koordinat Girisi (ENU metre)")
        form = QFormLayout(edit_box)
        self._p1_x = self._spin(self._field.pole_1.x)
        self._p1_y = self._spin(self._field.pole_1.y)
        self._p2_x = self._spin(self._field.pole_2.x)
        self._p2_y = self._spin(self._field.pole_2.y)
        form.addRow("Direk 1 (X, Y):", self._pair(self._p1_x, self._p1_y))
        form.addRow("Direk 2 (X, Y):", self._pair(self._p2_x, self._p2_y))
        btn_save = QPushButton("Saha Koordinatlarini Kaydet ve Uygula")
        btn_save.clicked.connect(self._save_field_yaml)
        form.addRow(btn_save)
        right_col.addWidget(edit_box)

        main_layout.addLayout(right_col, 2)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(50)

    def _spin(self, val: float) -> QDoubleSpinBox:
        sb = QDoubleSpinBox()
        sb.setRange(-500.0, 500.0)
        sb.setDecimals(2)
        sb.setValue(val)
        return sb

    def _pair(self, a: QWidget, b: QWidget) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(a)
        lay.addWidget(b)
        return w

    def _start_mission(self, mission_id: int) -> None:
        if not self._ros.start_cli.service_is_ready():
            self._telem_lbl.setText("HATA: /mission/start servisi hazir degil")
            return
        self._map.clear_trail()
        self._blue_proof_captured = False
        self._red_proof_captured = False
        req = StartMission.Request(mission_id=mission_id, field_yaml_path=str(self._field_yaml))
        self._ros.start_cli.call_async(req)

    def _abort_mission(self) -> None:
        if self._ros.abort_cli.service_is_ready():
            self._ros.abort_cli.call_async(AbortMission.Request(reason="gcs_operator_land"))

    def _save_field_yaml(self) -> None:
        with open(self._field_yaml, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
        data["field"]["pole_1_enu"] = [self._p1_x.value(), self._p1_y.value()]
        data["field"]["pole_2_enu"] = [self._p2_x.value(), self._p2_y.value()]
        out_path = Path("/tmp/lise_active_field.yaml")
        with open(out_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(data, fh, sort_keys=False)
        self._field_yaml = out_path
        self._field = load_field_config(out_path)
        self._map.set_field(self._field)

    def _refresh(self) -> None:
        rclpy.spin_once(self._ros, timeout_sec=0.0)
        st = self._ros.state
        ms = self._ros.status
        tm = self._ros.target_map

        if self._ros.latest_rgb is not None:
            self._cam_label.setPixmap(
                _rgb_to_pixmap(self._ros.latest_rgb, self._cam_label.width(), self._cam_label.height())
            )
            if tm is not None and tm.blue_square_locked and not self._blue_proof_captured:
                self._blue_proof_captured = True
                self._blue_proof_lbl.setPixmap(_rgb_to_pixmap(self._ros.latest_rgb, 300, 170))
            if tm is not None and tm.red_square_locked and not self._red_proof_captured:
                self._red_proof_captured = True
                self._red_proof_lbl.setPixmap(_rgb_to_pixmap(self._ros.latest_rgb, 300, 170))

        if st is not None:
            self._map.update_drone(st.position_enu.x, st.position_enu.y)
            spd = math.hypot(st.velocity_enu.x, st.velocity_enu.y)
            ekf_txt = "HAZIR" if (abs(st.latitude_deg) > 1.0 and st.connected) else "EKF ISINIYOR..."
            state_txt = ms.state if ms else "IDLE"
            elapsed = ms.elapsed_s if ms else 0.0
            lap = ms.lap if ms else 0
            red_d = "BIRAKILDI" if (ms and ms.red_payload_dropped) else "HAZIR"
            blue_d = "BIRAKILDI" if (ms and ms.blue_payload_dropped) else "HAZIR"
            clr = ms.min_pole_clearance_m if (ms and ms.min_pole_clearance_m >= 0) else -1.0
            self._telem_lbl.setText(
                f"MOD: {st.flight_mode} | ARM: {st.armed} | GPS/EKF: {ekf_txt} | BAT: {st.battery_voltage_v:.1f}V\n"
                f"ENU: ({st.position_enu.x:.1f}, {st.position_enu.y:.1f}, {st.position_enu.z:.1f}m) | HIZ: {spd:.1f} m/s\n"
                f"GOREV: {state_txt} | TUR: {lap} | SURE: {elapsed:.1f}s | DIREK MIN: {clr:.1f}m\n"
                f"KIRMIZI YUK (2x2 Mavi): {red_d} | MAVI YUK (1x1 Kirmizi): {blue_d}"
            )

        if tm is not None:
            blue_xy = (tm.blue_square_enu.x, tm.blue_square_enu.y) if tm.blue_square_locked else None
            red_xy = (tm.red_square_enu.x, tm.red_square_enu.y) if tm.red_square_locked else None
            self._map.update_targets(blue_xy, red_xy)


def main(args=None) -> None:
    if "cv2" in os.environ.get("QT_QPA_PLATFORM_PLUGIN_PATH", ""):
        os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    rclpy.init(args=args)
    default_field = Path(get_package_share_directory("lise_sim")) / "config" / "malatya_sim_field.yaml"
    ros_node = GcsRosClient()
    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    win = GcsMainWindow(ros_node, default_field)
    win.show()
    try:
        app.exec_()
    finally:
        win.close()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
