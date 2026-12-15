"""Lightweight 2D QPainter map of the 200x300 m Malatya field, drone trail, and locked targets."""

from __future__ import annotations

from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QBrush, QColor, QPainter, QPen
from PyQt5.QtWidgets import QWidget

from lise_mission.field_geometry import FieldConfig


class FieldMapWidget(QWidget):
    def __init__(self, field: FieldConfig, parent=None) -> None:
        super().__init__(parent)
        self._field = field
        self._trail: deque[tuple[float, float]] = deque(maxlen=600)
        self._drone_xy: tuple[float, float] | None = None
        self._blue_target: tuple[float, float] | None = None
        self._red_target: tuple[float, float] | None = None
        self.setMinimumSize(420, 300)

    def set_field(self, field: FieldConfig) -> None:
        self._field = field
        self.update()

    def update_drone(self, east: float, north: float) -> None:
        self._drone_xy = (east, north)
        if not self._trail or abs(self._trail[-1][0] - east) + abs(self._trail[-1][1] - north) > 0.5:
            self._trail.append((east, north))
        self.update()

    def update_targets(
        self,
        blue_xy: tuple[float, float] | None,
        red_xy: tuple[float, float] | None,
    ) -> None:
        self._blue_target = blue_xy
        self._red_target = red_xy
        self.update()

    def clear_trail(self) -> None:
        self._trail.clear()
        self.update()

    def _world_to_screen(self, x: float, y: float) -> QPointF:
        # Field view box covering X in [-30, 225], Y in [-30, 90]
        x_min, x_max = -30.0, 225.0
        y_min, y_max = -30.0, 90.0
        w = max(1, self.width() - 24)
        h = max(1, self.height() - 24)
        sx = 12.0 + (x - x_min) / (x_max - x_min) * w
        sy = self.height() - 12.0 - (y - y_min) / (y_max - y_min) * h
        return QPointF(sx, sy)

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(28, 42, 30))

        # Runway strip
        tl = self._world_to_screen(-20.0, 10.0)
        br = self._world_to_screen(40.0, -10.0)
        p.fillRect(QRectF(tl, br), QColor(65, 68, 72))

        # Start / Finish line
        p.setPen(QPen(QColor(255, 255, 255), 2, Qt.DashLine))
        p.drawLine(self._world_to_screen(self._field.finish_line_x_m, -14.0),
                   self._world_to_screen(self._field.finish_line_x_m, 14.0))

        # 30x100 m scan zone
        sz = self._field.scan_zone
        stl = self._world_to_screen(sz.x_min, sz.y_max)
        sbr = self._world_to_screen(sz.x_max, sz.y_min)
        p.setPen(QPen(QColor(235, 235, 120), 2, Qt.DashLine))
        p.setBrush(QBrush(QColor(235, 235, 120, 25)))
        p.drawRect(QRectF(stl, sbr))

        # Poles + 14 m outside clearance rings
        for label, pole in (("D1", self._field.pole_1), ("D2", self._field.pole_2)):
            c = self._world_to_screen(pole.x, pole.y)
            edge = self._world_to_screen(pole.x + 14.0, pole.y)
            r_px = abs(edge.x() - c.x())
            p.setPen(QPen(QColor(255, 140, 40, 140), 1, Qt.DotLine))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(c, r_px, r_px)
            p.setPen(QPen(QColor(255, 140, 40), 2))
            p.setBrush(QBrush(QColor(255, 140, 40)))
            p.drawEllipse(c, 5.0, 5.0)
            p.drawText(int(c.x() + 7), int(c.y() - 4), label)

        # Locked targets
        if self._blue_target is not None:
            bp = self._world_to_screen(*self._blue_target)
            p.setPen(QPen(QColor(120, 200, 255), 2))
            p.setBrush(QBrush(QColor(30, 100, 255)))
            p.drawRect(QRectF(bp.x() - 6, bp.y() - 6, 12, 12))
        if self._red_target is not None:
            rp = self._world_to_screen(*self._red_target)
            p.setPen(QPen(QColor(255, 150, 150), 2))
            p.setBrush(QBrush(QColor(235, 35, 35)))
            p.drawRect(QRectF(rp.x() - 5, rp.y() - 5, 10, 10))

        # Trail
        if len(self._trail) >= 2:
            p.setPen(QPen(QColor(0, 235, 180), 2))
            prev = self._world_to_screen(*self._trail[0])
            for pt in list(self._trail)[1:]:
                cur = self._world_to_screen(*pt)
                p.drawLine(prev, cur)
                prev = cur

        # Drone marker
        if self._drone_xy is not None:
            dp = self._world_to_screen(*self._drone_xy)
            p.setPen(QPen(QColor(255, 255, 255), 2))
            p.setBrush(QBrush(QColor(0, 255, 120)))
            p.drawEllipse(dp, 6.0, 6.0)
