"""Unit tests for Section 2 platform extensions:
- Air-Ground target handoff (applications/aerostack2/scripts/air_ground_handoff.py)
- Multi-vehicle Fleet Dashboard state logic (applications/nicegui/scripts/fleet_dashboard_logic.py)
- Fleet simulation scorers & submarine HIL overlay (tools/fleet_sim_scorer.py)
- Safety-gated RAI vehicle mission bridge (applications/rai/scripts/vehicle_mission_bridge.py)
- Sensor readiness matrix, Foxglove layout generator, and tools/validate.py
"""
from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import pytest
import yaml

from conftest import REPO, load_script


def test_air_ground_handoff_safety_and_standoff():
    mod = load_script(REPO / "applications/aerostack2/scripts/air_ground_handoff.py", "air_ground_handoff_test")
    core = mod.AirGroundHandoffCore(mod.HandoffConfig(standoff_distance_m=5.0, max_pursuit_radius_m=100.0))

    # Nominal vehicle handoff at (30, 40) from ground car at (0, 0) -> dist 50 m, standoff 5 m -> goal at (27, 36).
    report = mod.AerialTargetReport(
        target_id="car-7", class_name="car", confidence=0.85, timestamp_s=100.0, east_m=30.0, north_m=40.0
    )
    decision = core.evaluate(report, (0.0, 0.0), now_s=100.5)
    assert decision.accepted is True
    assert decision.allow_fire_request is True
    assert decision.goal_x_m == pytest.approx(27.0)
    assert decision.goal_y_m == pytest.approx(36.0)
    assert decision.distance_m == pytest.approx(50.0)

    # Sticky person safety: once a target_id is seen as a person, fire is refused even if later misclassified as car.
    person = mod.AerialTargetReport(
        target_id="id-42", class_name="person", confidence=0.9, timestamp_s=101.0, east_m=10.0, north_m=0.0
    )
    d_person = core.evaluate(person, (0.0, 0.0), now_s=101.2)
    assert d_person.accepted is True and d_person.allow_fire_request is False
    relabelled = mod.AerialTargetReport(
        target_id="id-42", class_name="motorcycle", confidence=0.9, timestamp_s=101.5, east_m=10.0, north_m=0.0
    )
    assert core.evaluate(relabelled, (0.0, 0.0), now_s=101.7).allow_fire_request is False

    # Stale, out-of-geofence, low-confidence, and e-stop rejections.
    assert core.evaluate(report, (0.0, 0.0), now_s=110.0).accepted is False
    far = mod.AerialTargetReport("car-9", "car", 0.9, 102.0, east_m=200.0, north_m=0.0)
    assert core.evaluate(far, (0.0, 0.0), now_s=102.1).accepted is False
    weak = mod.AerialTargetReport("car-9", "car", 0.1, 102.0, east_m=10.0, north_m=0.0)
    assert core.evaluate(weak, (0.0, 0.0), now_s=102.1).accepted is False

    core.set_estop(True)
    assert core.evaluate(report, (0.0, 0.0), now_s=100.6).accepted is False


def test_fleet_dashboard_registry_and_global_estop():
    mod = load_script(REPO / "applications/nicegui/scripts/fleet_dashboard_logic.py", "fleet_dashboard_logic_test")
    reg = mod.FleetRegistry(stale_timeout_s=5.0, low_battery_pct=20.0, high_rtt_ms=120.0)
    assert {"aerodrone", "racecar_turret", "submarine", "boat", "airplane", "lunar_rover"} <= set(reg.vehicles)

    reg.update("aerodrone", now_s=10.0, mode="GUIDED", armed=True, battery_pct=15.0, throttled=True, link_rtt_ms=180.0)
    reg.update("custom_ugv", now_s=10.0, kind="ugv", battery_pct=85.0, link_rtt_ms=20.0)
    assert reg.is_online("aerodrone", 12.0) is True
    assert reg.is_online("aerodrone", 20.0) is False

    snap = reg.snapshot(12.0)
    assert snap["online_count"] == 2
    msgs = [a["message"] for a in snap["alerts"]]
    assert any("Low battery" in m for m in msgs)
    assert any("throttling" in m for m in msgs)
    assert any("HaLow RTT" in m for m in msgs)

    # Global e-stop latches all vehicles and cannot be cleared by single-vehicle release.
    reg.set_global_estop(True)
    assert all(v.estop_engaged for v in reg.vehicles.values())
    assert reg.set_vehicle_estop("aerodrone", False) is True
    reg.set_global_estop(False)
    assert reg.set_vehicle_estop("aerodrone", False) is False


def test_fleet_sim_scorers_and_submarine_hil():
    mod = load_script(REPO / "tools/fleet_sim_scorer.py", "fleet_sim_scorer_test")

    sub_ok = mod.score_platform("submarine", {
        "waypoints_total": 10, "waypoints_reached": 10,
        "depth_errors_m": [0.1, 0.15, 0.2], "heading_errors_deg": [2.0, 4.0, 5.0],
        "min_depth_m": 1.0, "max_depth_m": 12.0,
    })
    assert sub_ok["passed"] is True
    sub_bad = mod.score_platform("submarine", {
        "waypoints_total": 10, "waypoints_reached": 5,
        "depth_errors_m": [1.2], "heading_errors_deg": [20.0],
        "min_depth_m": 0.5, "max_depth_m": 12.0,
    })
    assert sub_bad["passed"] is False

    boat_ok = mod.score_platform("boat", {
        "waypoints_total": 8, "waypoints_reached": 8,
        "cross_track_errors_m": [0.4, 0.8, 1.1], "geofence_violations": 0,
    })
    assert boat_ok["passed"] is True

    plane_ok = mod.score_platform("airplane", {
        "gps_denied_errors_m": [6.0, 9.0, 14.0, 22.0],
        "min_terrain_clearance_m": 85.0, "min_airspeed_mps": 16.5,
        "demnav_fixes": 20, "wildnav_fixes": 5,
    })
    assert plane_ok["passed"] is True

    rover_ok = mod.score_platform("lunar_rover", {
        "waypoints_total": 6, "waypoints_reached": 6,
        "slope_deg_samples": [5.0, 12.0, 18.0], "slip_ratio_samples": [0.05, 0.12, 0.2],
        "min_battery_pct": 55.0, "max_body_temp_c": 42.0,
    })
    assert rover_ok["passed"] is True

    # Validate submarine HIL overlay has open-file limits and clean YAML.
    hil = yaml.safe_load((REPO / "tools/submarine_hil_pi.yaml").read_text())
    for svc in hil["services"].values():
        assert svc["ulimits"]["nofile"]["hard"] <= 1 << 20


def test_rai_vehicle_mission_bridge_safety_gates():
    mod = load_script(REPO / "applications/rai/scripts/vehicle_mission_bridge.py", "rai_vehicle_bridge_test")
    bridge = mod.VehicleMissionBridge()

    # Valid aerial & ground waypoints pass; geofence & altitude violations are blocked.
    ok_air = bridge.dispatch("goto_waypoint", "aerodrone", {"x_m": 50, "y_m": 60, "z_m": 30, "speed_mps": 20})
    assert ok_air.accepted is True
    assert ok_air.sanitized_command["speed_mps"] == bridge.policy.aerial_max_speed_mps

    assert bridge.dispatch("goto_waypoint", "aerodrone", {"x_m": 900, "y_m": 0, "z_m": 30}).accepted is False
    assert bridge.dispatch("goto_waypoint", "aerodrone", {"x_m": 10, "y_m": 0, "z_m": 1.0}).accepted is False
    assert bridge.dispatch("goto_waypoint", "racecar_turret", {"x_m": 200, "y_m": 0}).accepted is False

    # Launcher fire is ALWAYS refused for LLM agents, both for people and vehicles.
    assert bridge.dispatch("request_launcher_fire", "aerodrone", {"target_class": "person"}).accepted is False
    assert bridge.dispatch("request_launcher_fire", "aerodrone", {"target_class": "car"}).accepted is False

    # SO-101 arm commands are projected through CBFSafetyFilter above the table.
    arm_dec = bridge.dispatch("move_arm_joints", "so101", {"joints": [0.0, 2.5, 3.0, 2.0, 0.0, 0.02]})
    assert arm_dec.accepted is True
    assert arm_dec.sanitized_command["min_clearance_m"] >= -1e-4

    # E-stop interlock blocks all subsequent commands until released.
    assert bridge.dispatch("trigger_estop", "all", {"engage": True}).accepted is True
    assert bridge.dispatch("goto_waypoint", "aerodrone", {"x_m": 10, "y_m": 10, "z_m": 25}).accepted is False
    assert bridge.dispatch("trigger_estop", "all", {"engage": False}).accepted is True
    assert bridge.dispatch("goto_waypoint", "aerodrone", {"x_m": 10, "y_m": 10, "z_m": 25}).accepted is True


def test_readiness_matrix_foxglove_and_validate_cli(tmp_path):
    val = load_script(REPO / "tools/validate.py", "validate_cli_test")
    fg = load_script(REPO / "tools/generate_foxglove_layout.py", "foxglove_gen_test")

    matrix, errors = val.validate_readiness_matrix()
    assert errors == [], f"Readiness matrix errors: {errors}"
    assert {"racecarneo", "so101", "aerodrone", "turret", "racecar_turret",
            "airplane", "boat", "submarine", "lunar_rover"} <= set(matrix["platforms"])

    # Every fault preset's overlays must exist on disk.
    for name, preset in val.FAULT_PRESETS.items():
        for overlay in preset["overlays"]:
            assert (REPO / overlay).is_file(), f"Fault preset {name} references missing {overlay}"

    # Every platform can generate a valid Foxglove layout JSON.
    for platform in matrix["platforms"]:
        layout = fg.build_foxglove_layout(platform, matrix)
        assert layout["name"] == f"CyberPhysics - {platform}"
        assert "3D!main" in layout["configById"]

    out_fg = tmp_path / "aerodrone.json"
    assert val.main(["foxglove", "--platform", "aerodrone", "--output", str(out_fg)]) == 0
    assert json.loads(out_fg.read_text())["globalVariables"]["platform"] == "aerodrone"
    assert val.main(["matrix"]) == 0
