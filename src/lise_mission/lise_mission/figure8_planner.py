"""Pure Mission 1 figure-8 (infinity) trajectory planner rounding both poles from the outside."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .field_geometry import FieldConfig, Point2D


@dataclass(frozen=True)
class Waypoint3D:
    x: float
    y: float
    z: float
    tag: str


def _arc_points(
    center: Point2D,
    radius: float,
    start_rad: float,
    end_rad: float,
    count: int,
    alt_m: float,
    tag: str,
) -> list[Waypoint3D]:
    pts: list[Waypoint3D] = []
    for i in range(count):
        frac = i / max(count - 1, 1)
        ang = start_rad + frac * (end_rad - start_rad)
        pts.append(
            Waypoint3D(
                x=round(center.x + radius * math.cos(ang), 3),
                y=round(center.y + radius * math.sin(ang), 3),
                z=alt_m,
                tag=tag,
            )
        )
    return pts


def plan_mission1_figure8(
    field: FieldConfig,
    cruise_alt_m: float = 12.0,
    pole_clearance_m: float = 14.0,
    arc_points: int = 7,
) -> list[Waypoint3D]:
    """Generate 2-lap figure-8 path matching Figure 8 (Sekil 8) with guaranteed outside pole turns."""
    if cruise_alt_m <= 2.0 or cruise_alt_m > field.max_altitude_agl_m:
        raise ValueError(f"Invalid cruise_alt_m: {cruise_alt_m}")
    if pole_clearance_m < 4.0:
        raise ValueError("pole_clearance_m must be >= 4.0 m to prevent pole-inside penalties")

    p1 = field.pole_1
    p2 = field.pole_2
    r = pole_clearance_m
    mid = Point2D((p1.x + p2.x) / 2.0, (p1.y + p2.y) / 2.0)

    # Axis vector from Pole 1 toward Pole 2
    axis_ang = math.atan2(p2.y - p1.y, p2.x - p1.x)
    south_ang = axis_ang - math.pi / 2.0
    north_ang = axis_ang + math.pi / 2.0
    outside_p2_ang = axis_ang
    outside_p1_ang = axis_ang + math.pi

    wps: list[Waypoint3D] = []

    # 1. Approach Pole 2 staying on the south/runway side of Pole 1
    wps.append(
        Waypoint3D(
            x=round(p1.x + r * math.cos(south_ang), 3),
            y=round(p1.y + r * math.sin(south_ang), 3),
            z=cruise_alt_m,
            tag="APPROACH_P2",
        )
    )

    # 2. Two full infinity laps: P2 outside -> cross -> P1 outside -> cross
    for lap in (1, 2):
        # Round Pole 2 OUTSIDE (south -> behind P2 -> north)
        wps.extend(
            _arc_points(
                p2, r, south_ang, north_ang, arc_points, cruise_alt_m, f"LAP{lap}_P2_OUT"
            )
        )
        # Diagonal cross through midpoint to south of Pole 1
        wps.append(Waypoint3D(round(mid.x, 3), round(mid.y, 3), cruise_alt_m, f"LAP{lap}_CROSS_TO_P1"))
        # Round Pole 1 OUTSIDE (south -> west/behind P1 -> north, i.e., clockwise: south -> south - pi)
        wps.extend(
            _arc_points(
                p1,
                r,
                south_ang,
                south_ang - math.pi,
                arc_points,
                cruise_alt_m,
                f"LAP{lap}_P1_OUT",
            )
        )
        # Diagonal cross through midpoint back to south of Pole 2
        wps.append(Waypoint3D(round(mid.x, 3), round(mid.y, 3), cruise_alt_m, f"LAP{lap}_CROSS_TO_P2"))

    # 3. Final exit turn behind Pole 2 (Sekil 8 requirement) -> return along south corridor -> Finish Line
    wps.extend(
        _arc_points(
            p2,
            r,
            south_ang,
            outside_p2_ang + math.pi / 4.0,
            max(4, arc_points // 2 + 1),
            cruise_alt_m,
            "EXIT_P2_OUT",
        )
    )
    wps.extend(
        _arc_points(
            p2,
            r,
            outside_p2_ang + math.pi / 4.0,
            south_ang,
            max(4, arc_points // 2 + 1),
            cruise_alt_m,
            "EXIT_P2_RETURN",
        )
    )
    wps.append(
        Waypoint3D(
            x=round(p1.x + r * math.cos(south_ang), 3),
            y=round(p1.y + r * math.sin(south_ang), 3),
            z=cruise_alt_m,
            tag="RETURN_CORRIDOR",
        )
    )
    # Cross Start/Finish line cleanly (4 m past finish_line_x_m)
    wps.append(
        Waypoint3D(
            x=round(field.finish_line_x_m - 4.0, 3),
            y=round(field.takeoff.y, 3),
            z=cruise_alt_m,
            tag="FINISH_LINE",
        )
    )
    # Move to safe landing point (between takeoff and pole 1/2 runway zone)
    wps.append(
        Waypoint3D(
            x=round(field.takeoff.x + 2.0, 3),
            y=round(field.takeoff.y, 3),
            z=cruise_alt_m,
            tag="LAND_ENTRY",
        )
    )
    return wps
