"""Behavior tests for Mission 1 figure-8 geometry, Mission 2 scan, and MissionFsm rules."""

from pathlib import Path

from lise_flight_bridge.domain import PayloadSlot
from lise_mission.field_geometry import Point2D, load_field_config
from lise_mission.figure8_planner import plan_mission1_figure8
from lise_mission.lawnmower_planner import (
    plan_mission2_exit,
    plan_mission2_pole2_approach,
    plan_mission2_scan_pattern,
)
from lise_mission.mission_fsm import (
    ActionKind,
    MissionFsm,
    MissionParams,
    MissionState,
    TelemetryInput,
    VisionInput,
)

FIELD_YAML = Path(__file__).resolve().parents[2] / "lise_sim" / "config" / "malatya_sim_field.yaml"


def test_field_yaml_enforces_150m_poles_and_30x100m_scan_zone():
    field = load_field_config(FIELD_YAML)
    assert field.pole_spacing_m() == 150.0
    assert field.scan_zone.width_x == 100.0
    assert field.scan_zone.width_y == 30.0
    assert field.mission1_timeout_s == 300.0
    assert field.mission2_timeout_s == 600.0


def test_mission1_figure8_keeps_outside_clearance_and_rounds_both_poles_twice():
    field = load_field_config(FIELD_YAML)
    wps = plan_mission1_figure8(field, cruise_alt_m=12.0, pole_clearance_m=14.0)

    for wp in wps:
        pt = Point2D(wp.x, wp.y)
        assert pt.distance_to(field.pole_1) >= 13.5
        assert pt.distance_to(field.pole_2) >= 13.5

    # Must go physically behind Pole 2 (x >= 193) in Lap 1, Lap 2, and Exit
    assert any(wp.tag == "LAP1_P2_OUT" and wp.x >= field.pole_2.x + 13.5 for wp in wps)
    assert any(wp.tag == "LAP2_P2_OUT" and wp.x >= field.pole_2.x + 13.5 for wp in wps)
    assert any(wp.tag == "EXIT_P2_OUT" and wp.x >= field.pole_2.x + 13.5 for wp in wps)
    # Must go physically behind Pole 1 (x <= 16.5) in both laps
    assert any(wp.tag == "LAP1_P1_OUT" and wp.x <= field.pole_1.x - 13.5 for wp in wps)
    assert any(wp.tag == "LAP2_P1_OUT" and wp.x <= field.pole_1.x - 13.5 for wp in wps)
    # Must cross finish line at the end
    assert any(wp.tag == "FINISH_LINE" and wp.x < field.finish_line_x_m for wp in wps)


def test_mission2_scan_covers_30x100m_zone_after_pole2_outside():
    field = load_field_config(FIELD_YAML)
    approach = plan_mission2_pole2_approach(field, scan_alt_m=18.0, pole_clearance_m=14.0)
    assert any(wp.x >= field.pole_2.x + 13.5 for wp in approach)

    scan = plan_mission2_scan_pattern(field, scan_alt_m=18.0, lane_spacing_m=15.0)
    ys = sorted({wp.y for wp in scan})
    assert len(ys) == 2
    assert ys[0] == 32.5 and ys[1] == 47.5
    assert min(wp.x for wp in scan) <= 60.0
    assert max(wp.x for wp in scan) >= 150.0

    exit_wps = plan_mission2_exit(field)
    assert any(wp.x <= field.pole_1.x - 13.5 for wp in exit_wps)
    assert any(wp.tag == "FINISH_LINE" and wp.x < field.finish_line_x_m for wp in exit_wps)


def test_mission2_fsm_gates_vision_until_pole2_and_drops_inverse_colors():
    field = load_field_config(FIELD_YAML)
    fsm = MissionFsm(field, MissionParams(align_settle_s=0.5, post_drop_wait_s=0.5))

    act = fsm.start(2, now_s=0.0)
    assert act.kind == ActionKind.TAKEOFF
    assert not fsm.vision_enabled

    # Complete takeoff -> enters M2_ROUND_POLE2; vision MUST stay False even if red target visible
    act = fsm.step(
        TelemetryInput(5.0, True, True, "GUIDED", 0.0, 0.0, 18.0, 0.0, 0.0, 0.0),
        VisionInput(red_locked=True, red_east=122.0, red_north=33.0),
    )
    assert fsm.state == MissionState.M2_ROUND_POLE2
    assert not fsm.vision_enabled

    # Fly through all Pole 2 approach waypoints
    t = 6.0
    while fsm.state == MissionState.M2_ROUND_POLE2:
        assert act.target_wp is not None
        act = fsm.step(
            TelemetryInput(t, True, True, "GUIDED", act.target_wp.x, act.target_wp.y, act.target_wp.z, 0.0, 0.0, 0.0),
            VisionInput(),
        )
        t += 1.0

    assert fsm.state == MissionState.M2_SCAN_AREA
    assert fsm.vision_enabled

    # Detect RED square first (order-independent) -> must align and drop BLUE_PAYLOAD
    act = fsm.step(
        TelemetryInput(t, True, True, "GUIDED", 140.0, 32.5, 18.0, 0.0, 0.0, 0.0),
        VisionInput(red_locked=True, red_east=122.0, red_north=33.0),
    )
    assert fsm.state == MissionState.M2_ALIGN_TARGET
    assert act.target_wp is not None and (act.target_wp.x, act.target_wp.y) == (122.0, 33.0)

    # Settle over red square for align_settle_s -> drops BLUE_PAYLOAD
    act = fsm.step(
        TelemetryInput(t + 1.0, True, True, "GUIDED", 122.1, 33.0, 6.0, 0.0, 0.0, 0.0),
        VisionInput(red_locked=True, red_east=122.0, red_north=33.0),
    )
    act = fsm.step(
        TelemetryInput(t + 2.0, True, True, "GUIDED", 122.0, 33.0, 6.0, 0.0, 0.0, 0.0),
        VisionInput(red_locked=True, red_east=122.0, red_north=33.0),
    )
    assert act.kind == ActionKind.DROP_PAYLOAD
    assert act.drop_slot == PayloadSlot.BLUE_PAYLOAD

    # Failsafe during mission ALWAYS commands LAND (never RTL)
    abort_act = fsm.step(
        TelemetryInput(t + 3.0, True, True, "GUIDED", 122.0, 33.0, 6.0, 0.0, 0.0, 0.0, failsafe_active=True),
        VisionInput(),
    )
    assert abort_act.kind == ActionKind.LAND
    assert fsm.state == MissionState.ABORTED


def test_failsafe_during_auto_land_still_completes_cleanly():
    field = load_field_config(FIELD_YAML)
    fsm = MissionFsm(field)
    fsm.start(1, now_s=0.0)
    fsm.state = MissionState.AUTO_LAND

    # Low battery failsafe while already descending in AUTO_LAND must not mark mission ABORTED
    act = fsm.step(
        TelemetryInput(200.0, True, True, "LAND", 0.0, 0.0, 3.0, 0.0, 0.0, -0.6, failsafe_active=True),
        VisionInput(),
    )
    assert act.kind == ActionKind.NONE
    assert fsm.state == MissionState.AUTO_LAND

    fsm.step(
        TelemetryInput(205.0, True, False, "LAND", 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, failsafe_active=True),
        VisionInput(),
    )
    assert fsm.state == MissionState.COMPLETE

    # Starting a second mission immediately after COMPLETE must not abort on stale takeoff failsafe
    act2 = fsm.start(2, now_s=210.0)
    assert act2.kind == ActionKind.TAKEOFF
    assert fsm.state == MissionState.TAKEOFF
    act_step = fsm.step(
        TelemetryInput(210.5, True, False, "LAND", 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, failsafe_active=True),
        VisionInput(),
    )
    assert act_step.kind == ActionKind.NONE
    assert fsm.state == MissionState.TAKEOFF
