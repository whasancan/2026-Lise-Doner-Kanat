"""Pure field geometry parser and validation for Malatya and real competition sites."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Point2D:
    x: float
    y: float

    def distance_to(self, other: "Point2D") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class ScanZone:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def width_x(self) -> float:
        return self.x_max - self.x_min

    @property
    def width_y(self) -> float:
        return self.y_max - self.y_min


@dataclass(frozen=True)
class FieldConfig:
    name: str
    takeoff: Point2D
    finish_line_x_m: float
    pole_1: Point2D
    pole_2: Point2D
    scan_zone: ScanZone
    landing_zone: Point2D
    max_altitude_agl_m: float
    mission1_timeout_s: float
    mission2_timeout_s: float
    max_drop_score_radius_m: float

    def pole_spacing_m(self) -> float:
        return self.pole_1.distance_to(self.pole_2)

    def min_pole_clearance_m(self, pt: Point2D) -> float:
        return min(pt.distance_to(self.pole_1), pt.distance_to(self.pole_2))


def load_field_config(yaml_path: str | Path) -> FieldConfig:
    with open(yaml_path, "r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    f = raw["field"]
    sz = f["scan_zone_enu"]
    lim = f["flight_limits"]

    cfg = FieldConfig(
        name=str(f["name"]),
        takeoff=Point2D(float(f["takeoff_enu"][0]), float(f["takeoff_enu"][1])),
        finish_line_x_m=float(f["finish_line_x_m"]),
        pole_1=Point2D(float(f["pole_1_enu"][0]), float(f["pole_1_enu"][1])),
        pole_2=Point2D(float(f["pole_2_enu"][0]), float(f["pole_2_enu"][1])),
        scan_zone=ScanZone(
            x_min=float(sz["x_min"]),
            x_max=float(sz["x_max"]),
            y_min=float(sz["y_min"]),
            y_max=float(sz["y_max"]),
        ),
        landing_zone=Point2D(float(f["landing_zone_enu"][0]), float(f["landing_zone_enu"][1])),
        max_altitude_agl_m=float(f["max_altitude_agl_m"]),
        mission1_timeout_s=float(lim["mission1_timeout_s"]),
        mission2_timeout_s=float(lim["mission2_timeout_s"]),
        max_drop_score_radius_m=float(lim["max_drop_score_radius_m"]),
    )
    if cfg.pole_spacing_m() < 10.0:
        raise ValueError("pole_1 and pole_2 are too close")
    if cfg.scan_zone.width_x <= 0.0 or cfg.scan_zone.width_y <= 0.0:
        raise ValueError("scan_zone bounds are invalid")
    if cfg.max_altitude_agl_m > 120.0:
        raise ValueError("max_altitude_agl_m exceeds SHGM 120 m limit")
    return cfg
