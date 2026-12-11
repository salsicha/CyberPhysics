#!/usr/bin/env python3
"""Standardized simulation and HIL acceptance scorer for fleet vehicles.

Extends CyberPhysics's automated acceptance scoring beyond Aerodrone and
RACECAR Turret to:
- ``submarine`` (BlueROV2 / ArduSub): waypoint completion, depth hold, heading.
- ``boat`` (BlueBoat / ArduRover): waypoint completion, cross-track error, geofence.
- ``airplane`` (ArduPlane): GPS-denied horizontal error, altitude clearance, airspeed.
- ``lunar_rover`` (Space ROS): traverse waypoints, terrain slope, slip, battery/thermal.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any


def _percentile(values: list[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(float(v) for v in values)
    rank = max(1, math.ceil((pct / 100.0) * len(ordered)))
    return ordered[rank - 1]


def score_submarine(telemetry: dict[str, Any]) -> dict[str, Any]:
    """Score BlueROV2 / ArduSub pipeline inspection mission telemetry."""
    wp_total = int(telemetry.get("waypoints_total", 0))
    wp_reached = int(telemetry.get("waypoints_reached", 0))
    depth_errors = [abs(float(x)) for x in telemetry.get("depth_errors_m", [])]
    heading_errors = [abs(float(x)) for x in telemetry.get("heading_errors_deg", [])]
    min_depth = float(telemetry.get("min_depth_m", 0.0))
    max_depth = float(telemetry.get("max_depth_m", 0.0))

    depth_p95 = _percentile(depth_errors, 95.0)
    heading_p95 = _percentile(heading_errors, 95.0)
    completion = (wp_reached / wp_total) if wp_total > 0 else 0.0

    checks = {
        "waypoints_complete": wp_total > 0 and completion >= 0.95,
        "depth_hold_p95": bool(depth_errors) and depth_p95 <= 0.5,
        "heading_hold_p95": bool(heading_errors) and heading_p95 <= 12.0,
        "depth_envelope": min_depth >= 0.0 and max_depth <= 50.0,
    }
    return {
        "platform": "submarine",
        "passed": all(checks.values()),
        "checks": checks,
        "metrics": {
            "waypoint_completion": round(completion, 4),
            "depth_error_median_m": round(_percentile(depth_errors, 50.0), 4),
            "depth_error_p95_m": round(depth_p95, 4),
            "heading_error_p95_deg": round(heading_p95, 4),
            "max_depth_m": round(max_depth, 4),
        },
    }


def score_boat(telemetry: dict[str, Any]) -> dict[str, Any]:
    """Score BlueBoat / ArduRover harbor survey mission telemetry."""
    wp_total = int(telemetry.get("waypoints_total", 0))
    wp_reached = int(telemetry.get("waypoints_reached", 0))
    xtrack = [abs(float(x)) for x in telemetry.get("cross_track_errors_m", [])]
    geofence_breaches = int(telemetry.get("geofence_violations", 0))

    xtrack_p95 = _percentile(xtrack, 95.0)
    completion = (wp_reached / wp_total) if wp_total > 0 else 0.0
    checks = {
        "waypoints_complete": wp_total > 0 and completion >= 0.95,
        "cross_track_p95": bool(xtrack) and xtrack_p95 <= 3.0,
        "geofence_clear": geofence_breaches == 0,
    }
    return {
        "platform": "boat",
        "passed": all(checks.values()),
        "checks": checks,
        "metrics": {
            "waypoint_completion": round(completion, 4),
            "cross_track_median_m": round(_percentile(xtrack, 50.0), 4),
            "cross_track_p95_m": round(xtrack_p95, 4),
            "geofence_violations": geofence_breaches,
        },
    }


def score_airplane(telemetry: dict[str, Any]) -> dict[str, Any]:
    """Score ArduPlane fixed-wing GPS-denied navigation telemetry."""
    horiz_errors = [abs(float(x)) for x in telemetry.get("gps_denied_errors_m", [])]
    min_agl = float(telemetry.get("min_terrain_clearance_m", 0.0))
    min_airspeed = float(telemetry.get("min_airspeed_mps", 0.0))
    demnav_fixes = int(telemetry.get("demnav_fixes", 0))
    wildnav_fixes = int(telemetry.get("wildnav_fixes", 0))

    p50 = _percentile(horiz_errors, 50.0)
    p95 = _percentile(horiz_errors, 95.0)
    checks = {
        "gps_denied_median": bool(horiz_errors) and p50 <= 15.0,
        "gps_denied_p95": bool(horiz_errors) and p95 <= 35.0,
        "terrain_clearance": min_agl >= 30.0,
        "airspeed_above_stall": min_airspeed >= 10.0,
        "visual_or_dem_fixes": (demnav_fixes + wildnav_fixes) >= 5,
    }
    return {
        "platform": "airplane",
        "passed": all(checks.values()),
        "checks": checks,
        "metrics": {
            "gps_denied_median_m": round(p50, 4),
            "gps_denied_p95_m": round(p95, 4),
            "min_terrain_clearance_m": round(min_agl, 4),
            "min_airspeed_mps": round(min_airspeed, 4),
            "demnav_fixes": demnav_fixes,
            "wildnav_fixes": wildnav_fixes,
        },
    }


def score_lunar_rover(telemetry: dict[str, Any]) -> dict[str, Any]:
    """Score Space ROS lunar rover south-pole traverse telemetry."""
    wp_total = int(telemetry.get("waypoints_total", 0))
    wp_reached = int(telemetry.get("waypoints_reached", 0))
    slopes = [abs(float(x)) for x in telemetry.get("slope_deg_samples", [])]
    slips = [abs(float(x)) for x in telemetry.get("slip_ratio_samples", [])]
    min_battery = float(telemetry.get("min_battery_pct", 0.0))
    max_temp_c = float(telemetry.get("max_body_temp_c", 0.0))

    max_slope = max(slopes) if slopes else 0.0
    p95_slip = _percentile(slips, 95.0)
    completion = (wp_reached / wp_total) if wp_total > 0 else 0.0
    checks = {
        "waypoints_complete": wp_total > 0 and completion >= 0.95,
        "slope_within_limit": bool(slopes) and max_slope <= 25.0,
        "slip_p95_bounded": bool(slips) and p95_slip <= 0.35,
        "battery_reserve": min_battery >= 20.0,
        "thermal_margin": max_temp_c <= 85.0,
    }
    return {
        "platform": "lunar_rover",
        "passed": all(checks.values()),
        "checks": checks,
        "metrics": {
            "waypoint_completion": round(completion, 4),
            "max_slope_deg": round(max_slope, 4),
            "slip_ratio_p95": round(p95_slip, 4),
            "min_battery_pct": round(min_battery, 4),
            "max_body_temp_c": round(max_temp_c, 4),
        },
    }


SCORERS = {
    "submarine": score_submarine,
    "boat": score_boat,
    "airplane": score_airplane,
    "lunar_rover": score_lunar_rover,
}


def score_platform(platform: str, telemetry: dict[str, Any]) -> dict[str, Any]:
    if platform not in SCORERS:
        raise ValueError(f"Unsupported platform '{platform}'. Choose from: {', '.join(sorted(SCORERS))}")
    return SCORERS[platform](telemetry)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--platform", required=True, choices=sorted(SCORERS))
    parser.add_argument("--input", type=Path, required=True, help="Telemetry JSON file")
    parser.add_argument("--output", type=Path, default=None, help="Optional summary JSON output path")
    args = parser.parse_args(argv)

    telemetry = json.loads(args.input.read_text())
    result = score_platform(args.platform, telemetry)
    text = json.dumps(result, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
