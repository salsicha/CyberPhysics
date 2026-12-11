#!/usr/bin/env python3
"""Unified CyberPhysics simulation, HIL, and readiness validation CLI.

Consolidates the repository's scattered validation entry points behind one tool:
- ``matrix``: validate ``systems/sensor_readiness_matrix.yaml`` against real
  ``hardware/*.md`` and ``compositions/*.yaml`` files and print a Markdown table.
- ``faults``: list deterministic fault-injection presets (nominal, degraded
  sensor, GPS-denied, HaLow edge link, camera stamp skew).
- ``foxglove``: generate Foxglove Studio inspection layouts for any platform.
- ``preflight``: run ``tools/preflight_check.py``.
- ``score``: run ``tools/fleet_sim_scorer.py`` on a telemetry JSON file.
- ``trials``: delegate to ``tools/run_sim_trials.py`` for N-run statistics.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "tools"))

import fleet_sim_scorer  # noqa: E402
import generate_foxglove_layout  # noqa: E402
import preflight_check  # noqa: E402
import run_sim_trials  # noqa: E402

FAULT_PRESETS: dict[str, dict[str, Any]] = {
    "nominal": {
        "description": "Clean nominal sensors and local low-latency link",
        "overlays": [],
        "env": {},
    },
    "gps_denied": {
        "description": "150 s GPS 1 denial at cruise forcing DemNav/WildNav/EKF3 source set 2",
        "overlays": ["tools/gps_denied_sim_control.yaml"],
        "env": {"GPS_DENIAL_DURATION_S": "150"},
    },
    "stamp_skew": {
        "description": "+50 ms camera-to-odometry timestamp mismatch (tests tracker still-hold)",
        "overlays": ["tools/camera_delay.yaml"],
        "env": {"CAMERA_DELAY_S": "0.15", "CAMERA_STAMP_SHIFT_S": "0.05"},
    },
    "gps_input_burst": {
        "description": "Late and bursty GPS_INPUT corrections (tests bridge CorrectionGate)",
        "overlays": ["tools/gps_input_delay.yaml"],
        "env": {},
    },
    "halow_edge": {
        "description": "Wi-Fi HaLow edge-of-range link (1 Mbps, 120 ms delay, 3.5% loss)",
        "overlays": ["tools/halow_link_sim.yaml"],
        "env": {"HALOW_PROFILE": "edge"},
    },
}


def validate_readiness_matrix(
    matrix_path: Path = generate_foxglove_layout.DEFAULT_MATRIX,
    repo_root: Path = REPO_ROOT,
) -> tuple[dict[str, Any], list[str]]:
    """Verify every platform entry points to real hardware docs & compositions."""
    matrix = generate_foxglove_layout.load_matrix(matrix_path)
    errors: list[str] = []
    for name, spec in matrix["platforms"].items():
        for field in ("hardware_doc", "composition", "hardware_composition"):
            rel = spec.get(field)
            if not rel or not (repo_root / rel).is_file():
                errors.append(f"{name}: missing {field} -> {rel}")
        if not spec.get("sensors"):
            errors.append(f"{name}: must declare at least one sensor")
        if not spec.get("actuators"):
            errors.append(f"{name}: must declare at least one actuator")
        for sensor in spec.get("sensors", []):
            for req in ("name", "topic", "msg_type", "frame_id", "rate_hz", "hardware_item"):
                if req not in sensor:
                    errors.append(f"{name}.{sensor.get('name', '?')}: missing '{req}'")
    return matrix, errors


def format_matrix_markdown(matrix: dict[str, Any]) -> str:
    lines = [
        "# CyberPhysics Simulation Readiness Matrix",
        "",
        "| Platform | Hardware BOM | Sim Composition | Sensors | Actuators |",
        "|---|---|---|---:|---:|",
    ]
    for name, spec in matrix["platforms"].items():
        lines.append(
            f"| `{name}` | `{spec['hardware_doc']}` | `{spec['composition']}` | "
            f"{len(spec.get('sensors', []))} | {len(spec.get('actuators', []))} |"
        )
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_matrix = sub.add_parser("matrix", help="Verify and display the sensor readiness matrix")
    p_matrix.add_argument("--json", action="store_true")

    sub.add_parser("faults", help="List reusable fault-injection presets")

    p_fg = sub.add_parser("foxglove", help="Generate a Foxglove Studio layout for a platform")
    p_fg.add_argument("--platform", required=True)
    p_fg.add_argument("--output", type=Path, default=None)

    p_pre = sub.add_parser("preflight", help="Run host/companion pre-flight checks")
    p_pre.add_argument("--tag", default=None)
    p_pre.add_argument("--strict", action="store_true")
    p_pre.add_argument("--json", action="store_true")

    p_score = sub.add_parser("score", help="Score a fleet telemetry JSON file")
    p_score.add_argument("--platform", required=True, choices=sorted(fleet_sim_scorer.SCORERS))
    p_score.add_argument("--input", type=Path, required=True)
    p_score.add_argument("--output", type=Path, default=None)

    p_trials = sub.add_parser("trials", help="Run N seeded trials of a named suite")
    p_trials.add_argument("--suite", required=True, choices=sorted(run_sim_trials.SUITES))
    p_trials.add_argument("--trials", type=int, default=5)
    p_trials.add_argument("--base-seed", type=int, default=100)
    p_trials.add_argument("--dry-run", action="store_true")
    p_trials.add_argument("--output", type=Path, default=None)

    args = parser.parse_args(argv)

    if args.cmd == "matrix":
        matrix, errors = validate_readiness_matrix()
        if errors:
            for err in errors:
                print(f"ERROR: {err}", file=sys.stderr)
            return 1
        if args.json:
            print(json.dumps(matrix, indent=2))
        else:
            print(format_matrix_markdown(matrix))
        return 0

    if args.cmd == "faults":
        print(json.dumps(FAULT_PRESETS, indent=2))
        return 0

    if args.cmd == "foxglove":
        fg_args = ["--platform", args.platform]
        if args.output:
            fg_args.extend(["--output", str(args.output)])
        return generate_foxglove_layout.main(fg_args)

    if args.cmd == "preflight":
        pre_args: list[str] = []
        if args.tag:
            pre_args.extend(["--tag", args.tag])
        if args.strict:
            pre_args.append("--strict")
        if args.json:
            pre_args.append("--json")
        return preflight_check.main(pre_args)

    if args.cmd == "score":
        s_args = ["--platform", args.platform, "--input", str(args.input)]
        if args.output:
            s_args.extend(["--output", str(args.output)])
        return fleet_sim_scorer.main(s_args)

    if args.cmd == "trials":
        t_args = ["--suite", args.suite, "--trials", str(args.trials), "--base-seed", str(args.base_seed)]
        if args.dry_run:
            t_args.append("--dry-run")
        if args.output:
            t_args.extend(["--output", str(args.output)])
        return run_sim_trials.main(t_args)

    return 2


if __name__ == "__main__":
    sys.exit(main())
