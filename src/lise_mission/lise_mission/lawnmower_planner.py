"""Pure Mission 2 trajectory planner: mandatory Pole 2 outside pass + 30x100 m lawnmower scan + exit."""

from __future__ import annotations

import math

from .field_geometry import FieldConfig
from .figure8_planner import Waypoint3D, _arc_points


def plan_mission2_pole2_approach(
    field: FieldConfig,
    scan_alt_m: float = 18.0,
    pole_clearance_m: float = 14.0,
    arc_points: int = 7,
) -> list[Waypoint3D]:
    """Approach Pole 2 and round it from the outside BEFORE enabling target detection (rule 10.2.2)."""
    p1 = field.pole_1
    p2 = field.pole_2
    r = pole_clearance_m
    axis_ang = math.atan2(p2.y - p1.y, p2.x - p1.x)
    south_ang = axis_ang - math.pi / 2.0
    north_ang = axis_ang + math.pi / 2.0

    wps = [
        Waypoint3D(
            x=round(p1.x + r * math.cos(south_ang), 3),
            y=round(p1.y + r * math.sin(south_ang), 3),
            z=scan_alt_m,
            tag="M2_APPROACH_P2",
        )
    ]
    wps.extend(_arc_points(p2, r, south_ang, north_ang, arc_points, scan_alt_m, "M2_ROUND_P2_OUT"))
    return wps


def plan_mission2_scan_pattern(
    field: FieldConfig,
    scan_alt_m: float = 18.0,
    lane_spacing_m: float = 15.0,
    segment_step_m: float = 25.0,
) -> list[Waypoint3D]:
    """Generate boustrophedon scan lanes covering the 30x100 m scan zone starting from the East side."""
    sz = field.scan_zone
    margin_y = min(7.5, lane_spacing_m / 2.0)
    y_vals: list[float] = []
    y = sz.y_min + margin_y
    while y <= sz.y_max - margin_y + 1e-6:
        y_vals.append(round(y, 2))
        y += lane_spacing_m
    if not y_vals:
        y_vals = [round((sz.y_min + sz.y_max) / 2.0, 2)]

    wps: list[Waypoint3D] = []
    westbound = True  # Coming off Pole 2 (East side), enter scan zone from x_max heading West
    for lane_idx, lane_y in enumerate(y_vals):
        x_start = sz.x_max - 4.0 if westbound else sz.x_min + 4.0
        x_end = sz.x_min + 4.0 if westbound else sz.x_max - 4.0
        dist = abs(x_end - x_start)
        steps = max(2, int(math.ceil(dist / segment_step_m)))
        for s in range(steps + 1):
            frac = s / steps
            x = x_start + frac * (x_end - x_start)
            wps.append(Waypoint3D(round(x, 2), lane_y, scan_alt_m, f"SCAN_L{lane_idx}"))
        westbound = not westbound
    return wps


def plan_mission2_exit(
    field: FieldConfig,
    cruise_alt_m: float = 12.0,
    pole_clearance_m: float = 14.0,
    arc_points: int = 6,
) -> list[Waypoint3D]:
    """Exit scan zone around Pole 1 outside, cross Start/Finish line, and stage for landing."""
    p1 = field.pole_1
    p2 = field.pole_2
    r = pole_clearance_m
    axis_ang = math.atan2(p2.y - p1.y, p2.x - p1.x)
    north_ang = axis_ang + math.pi / 2.0
    south_ang = axis_ang - math.pi / 2.0

    # Round Pole 1 outside from North -> West -> South (counter-clockwise: north_ang -> north_ang + pi)
    wps = _arc_points(p1, r, north_ang, north_ang + math.pi, arc_points, cruise_alt_m, "M2_EXIT_P1_OUT")
    wps.append(
        Waypoint3D(
            x=round(field.finish_line_x_m - 4.0, 3),
            y=round(field.takeoff.y, 3),
            z=cruise_alt_m,
            tag="FINISH_LINE",
        )
    )
    wps.append(
        Waypoint3D(
            x=round(field.takeoff.x + 2.0, 3),
            y=round(field.takeoff.y, 3),
            z=cruise_alt_m,
            tag="LAND_ENTRY",
        )
    )
    return wps
