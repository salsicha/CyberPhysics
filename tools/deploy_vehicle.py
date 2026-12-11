#!/usr/bin/env python3
"""Idempotent vehicle deployment helper for Pi 5 and Jetson Orin targets.

Synchronizes the minimal runtime configuration/scripts for a chosen vehicle
platform via ``rsync``, verifies image availability on the remote target, and
runs ``tools/preflight_check.py`` before starting the hardware composition.
"""
from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class VehicleProfile:
    name: str
    composition: str
    tag: str
    sync_paths: tuple[str, ...]
    env_files: tuple[str, ...] = ()


VEHICLES: dict[str, VehicleProfile] = {
    "aerodrone": VehicleProfile(
        name="aerodrone",
        composition="compositions/aerodrone_hardware.yaml",
        tag="arm64",
        sync_paths=(
            "compositions/",
            "systems/aerodrone/",
            "systems/ros2/",
            "applications/aerostack2/config/",
            "applications/aerostack2/scripts/",
            "tools/preflight_check.py",
            "tools/configure_dds_buffers.py",
        ),
        env_files=("systems/aerodrone/config/topics.env",),
    ),
    "airplane": VehicleProfile(
        name="airplane",
        composition="compositions/airplane_hardware.yaml",
        tag="arm64",
        sync_paths=(
            "compositions/",
            "systems/airplane/",
            "systems/ros2/",
            "tools/preflight_check.py",
            "tools/doctor.sh",
        ),
        env_files=("systems/airplane/config/blueos.env",),
    ),
    "boat": VehicleProfile(
        name="boat",
        composition="compositions/boat_hardware.yaml",
        tag="arm64",
        sync_paths=("compositions/", "systems/boat/", "systems/ros2/", "tools/preflight_check.py"),
    ),
    "submarine": VehicleProfile(
        name="submarine",
        composition="compositions/submarine_hardware.yaml",
        tag="arm64",
        sync_paths=("compositions/", "systems/submarine/", "systems/ros2/", "tools/preflight_check.py"),
    ),
    "racecarneo": VehicleProfile(
        name="racecarneo",
        composition="compositions/racecarneo_hardware.yaml",
        tag="arm64",
        sync_paths=(
            "compositions/",
            "systems/racecarneo/",
            "systems/ros2/",
            "applications/nicegui/scripts/",
            "tools/preflight_check.py",
            "tools/jetson_gpu_smoke.sh",
            "tools/jetson_gpu_smoke.py",
        ),
    ),
    "racecar_turret": VehicleProfile(
        name="racecar_turret",
        composition="compositions/racecar_turret_hardware.yaml",
        tag="arm64",
        sync_paths=(
            "compositions/",
            "systems/racecarneo/",
            "systems/racecar_turret/",
            "systems/ros2/",
            "applications/nicegui/scripts/",
            "tools/preflight_check.py",
            "tools/jetson_gpu_smoke.sh",
            "tools/jetson_gpu_smoke.py",
        ),
    ),
}


def build_deploy_plan(
    vehicle: str,
    host: str,
    remote_dir: str = "/home/pi/cyberphysics",
    pull_images: bool = False,
    start: bool = False,
    strict_preflight: bool = False,
) -> list[list[str]]:
    """Return the ordered list of host commands implementing an idempotent deploy."""
    if vehicle not in VEHICLES:
        raise ValueError(f"Unknown vehicle '{vehicle}'. Choose from: {', '.join(sorted(VEHICLES))}")
    if not host or any(ch.isspace() for ch in host):
        raise ValueError(f"Invalid SSH host: {host!r}")
    profile = VEHICLES[vehicle]
    q_dir = shlex.quote(remote_dir)

    commands: list[list[str]] = [
        ["ssh", host, f"mkdir -p {q_dir}"],
        [
            "rsync", "-az", "--delete", "--relative",
            *profile.sync_paths,
            f"{host}:{remote_dir}/",
        ],
    ]

    preflight_cmd = f"cd {q_dir} && python3 tools/preflight_check.py --tag {shlex.quote(profile.tag)}"
    if strict_preflight:
        preflight_cmd += " --strict"
    commands.append(["ssh", host, preflight_cmd])

    compose_prefix = f"cd {q_dir} && CYBERPHYSICS_TAG={shlex.quote(profile.tag)} docker compose"
    for env_file in profile.env_files:
        compose_prefix += f" --env-file {shlex.quote(env_file)}"
    compose_prefix += f" -f {shlex.quote(profile.composition)}"

    commands.append(["ssh", host, f"{compose_prefix} config --quiet"])
    if pull_images:
        commands.append(["ssh", host, f"{compose_prefix} pull"])
    if start:
        commands.append(["ssh", host, f"{compose_prefix} up -d --remove-orphans"])
    return commands


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="List supported vehicles as JSON")
    parser.add_argument("--vehicle", choices=sorted(VEHICLES), help="Target vehicle profile")
    parser.add_argument("--host", help="SSH destination (e.g. pi@192.168.1.193)")
    parser.add_argument("--remote-dir", default="/home/pi/cyberphysics")
    parser.add_argument("--pull", action="store_true", help="Pull images before starting")
    parser.add_argument("--start", action="store_true", help="Start stack after pre-flight passes")
    parser.add_argument("--strict-preflight", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing")
    args = parser.parse_args(argv)

    if args.list:
        print(json.dumps({k: asdict(v) for k, v in VEHICLES.items()}, indent=2))
        return 0
    if not args.vehicle or not args.host:
        parser.error("--vehicle and --host are required unless --list is set")

    plan = build_deploy_plan(
        vehicle=args.vehicle,
        host=args.host,
        remote_dir=args.remote_dir,
        pull_images=args.pull,
        start=args.start,
        strict_preflight=args.strict_preflight,
    )
    for cmd in plan:
        print("+", " ".join(shlex.quote(c) for c in cmd))
        if not args.dry_run:
            proc = subprocess.run(cmd, cwd=str(REPO_ROOT), check=False)
            if proc.returncode != 0:
                return proc.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
