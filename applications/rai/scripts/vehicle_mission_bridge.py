#!/usr/bin/env python3
"""Deterministic safety-gated tool bridge connecting RAI agents to CyberPhysics vehicles.

LLM/VLM mission planners (``applications/rai``) invoke typed high-level tools
(``goto_waypoint``, ``set_loiter``, ``track_target``, ``move_arm_joints``,
``trigger_estop``, ``request_launcher_fire``) through ``VehicleMissionBridge``.
Every request is checked against deterministic code invariants BEFORE any ROS
message or action goal can be dispatched:
- Global e-stop interlock blocks all motion and actuator tools.
- Aerial waypoints enforce geofence radius and [min_alt_m, max_alt_m] limits.
- Ground waypoints enforce geofence radius and max speed limits.
- SO-101 arm targets pass through ``CBFSafetyFilter`` (table clearance + joint limits).
- ``request_launcher_fire`` is ALWAYS refused for autonomous LLM execution and
  never permitted against people; physical human confirmation remains mandatory.
"""
from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
_SO101_SCRIPTS = REPO_ROOT / "applications" / "so101" / "scripts"
if str(_SO101_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SO101_SCRIPTS))

from cbf_safety_filter import CBFSafetyFilter  # noqa: E402

PERSON_CLASSES = frozenset({"person", "pedestrian", "people"})


@dataclass(frozen=True)
class MissionSafetyPolicy:
    aerial_geofence_radius_m: float = 500.0
    aerial_min_alt_m: float = 5.0
    aerial_max_alt_m: float = 120.0
    aerial_max_speed_mps: float = 12.0
    ground_geofence_radius_m: float = 150.0
    ground_max_speed_mps: float = 3.0
    arm_table_clearance_m: float = 0.02
    allow_autonomous_fire: bool = False  # Enforced False for LLM agents


@dataclass(frozen=True)
class ToolDecision:
    tool: str
    vehicle: str
    accepted: bool
    reason: str
    sanitized_command: dict[str, Any] | None = None
    timestamp_s: float = 0.0


class VehicleMissionBridge:
    """Safety-gated mission dispatcher between RAI and Aerostack2 / Nav2 / SO-101."""

    def __init__(
        self,
        policy: MissionSafetyPolicy | None = None,
        arm_cbf: CBFSafetyFilter | None = None,
    ):
        self.policy = policy or MissionSafetyPolicy()
        self.arm_cbf = arm_cbf or CBFSafetyFilter(table_clearance_m=self.policy.arm_table_clearance_m)
        self.estop_engaged = False
        self.arm_joints = np.zeros(6, dtype=np.float64)
        self.audit_log: list[ToolDecision] = []

    def _record(
        self,
        tool: str,
        vehicle: str,
        accepted: bool,
        reason: str,
        cmd: dict[str, Any] | None = None,
    ) -> ToolDecision:
        decision = ToolDecision(
            tool=tool,
            vehicle=vehicle,
            accepted=accepted,
            reason=reason,
            sanitized_command=cmd,
            timestamp_s=time.time(),
        )
        self.audit_log.append(decision)
        return decision

    def update_arm_state(self, joints: list[float] | np.ndarray) -> None:
        q = np.asarray(joints, dtype=np.float64).reshape(6)
        if not np.all(np.isfinite(q)):
            raise ValueError("Arm joint state must be finite")
        self.arm_joints = q

    def dispatch(self, tool: str, vehicle: str, args: dict[str, Any]) -> ToolDecision:
        if tool == "trigger_estop":
            engage = bool(args.get("engage", True))
            self.estop_engaged = engage
            return self._record(tool, vehicle, True, "e-stop updated", {"engage": engage})

        if self.estop_engaged:
            return self._record(tool, vehicle, False, "blocked: global e-stop is engaged")

        if tool == "request_launcher_fire":
            target_cls = str(args.get("target_class", "")).strip().lower()
            if not target_cls or target_cls in PERSON_CLASSES or args.get("person_seen"):
                return self._record(tool, vehicle, False, "refused: never fire at people")
            return self._record(
                tool,
                vehicle,
                False,
                "refused: autonomous LLM firing is disabled; operator confirmation required",
            )

        if tool == "goto_waypoint":
            return self._handle_goto(vehicle, args)
        if tool == "set_loiter":
            return self._handle_loiter(vehicle, args)
        if tool == "track_target":
            return self._handle_track(vehicle, args)
        if tool == "move_arm_joints":
            return self._handle_arm_joints(vehicle, args)
        return self._record(tool, vehicle, False, f"unknown tool: {tool}")

    def _handle_goto(self, vehicle: str, args: dict[str, Any]) -> ToolDecision:
        try:
            x = float(args["x_m"])
            y = float(args["y_m"])
            z = float(args.get("z_m", 0.0))
            speed = float(args.get("speed_mps", 2.0))
        except (KeyError, TypeError, ValueError):
            return self._record("goto_waypoint", vehicle, False, "invalid waypoint coordinates")
        if not all(math.isfinite(v) for v in (x, y, z, speed)) or speed <= 0.0:
            return self._record("goto_waypoint", vehicle, False, "non-finite waypoint or non-positive speed")

        dist = math.hypot(x, y)
        if vehicle in {"aerodrone", "airplane"}:
            if dist > self.policy.aerial_geofence_radius_m:
                return self._record(
                    "goto_waypoint", vehicle, False,
                    f"geofence violation: {dist:.1f}m > {self.policy.aerial_geofence_radius_m:.1f}m",
                )
            if not (self.policy.aerial_min_alt_m <= z <= self.policy.aerial_max_alt_m):
                return self._record(
                    "goto_waypoint", vehicle, False,
                    f"altitude {z:.1f}m outside [{self.policy.aerial_min_alt_m}, {self.policy.aerial_max_alt_m}]m",
                )
            clamped_speed = min(speed, self.policy.aerial_max_speed_mps)
            return self._record(
                "goto_waypoint", vehicle, True, "ok",
                {"x_m": x, "y_m": y, "z_m": z, "speed_mps": clamped_speed},
            )

        if vehicle in {"racecarneo", "racecar_turret", "boat", "lunar_rover"}:
            if dist > self.policy.ground_geofence_radius_m:
                return self._record(
                    "goto_waypoint", vehicle, False,
                    f"geofence violation: {dist:.1f}m > {self.policy.ground_geofence_radius_m:.1f}m",
                )
            clamped_speed = min(speed, self.policy.ground_max_speed_mps)
            return self._record(
                "goto_waypoint", vehicle, True, "ok",
                {"x_m": x, "y_m": y, "speed_mps": clamped_speed},
            )

        return self._record("goto_waypoint", vehicle, False, f"unsupported vehicle for goto_waypoint: {vehicle}")

    def _handle_loiter(self, vehicle: str, args: dict[str, Any]) -> ToolDecision:
        duration_s = float(args.get("duration_s", 10.0))
        if not math.isfinite(duration_s) or duration_s <= 0.0 or duration_s > 600.0:
            return self._record("set_loiter", vehicle, False, "loiter duration must be in (0, 600] s")
        return self._record("set_loiter", vehicle, True, "ok", {"duration_s": duration_s})

    def _handle_track(self, vehicle: str, args: dict[str, Any]) -> ToolDecision:
        target_id = str(args.get("target_id", "")).strip()
        if not target_id:
            return self._record("track_target", vehicle, False, "target_id is required")
        mode = str(args.get("mode", "centered")).strip().lower()
        if mode not in {"centered", "slant", "observe"}:
            return self._record("track_target", vehicle, False, f"unsupported tracking mode: {mode}")
        return self._record("track_target", vehicle, True, "ok", {"target_id": target_id, "mode": mode})

    def _handle_arm_joints(self, vehicle: str, args: dict[str, Any]) -> ToolDecision:
        if vehicle != "so101":
            return self._record("move_arm_joints", vehicle, False, "move_arm_joints only applies to so101")
        raw = args.get("joints")
        if not isinstance(raw, (list, tuple)) or len(raw) != 6:
            return self._record("move_arm_joints", vehicle, False, "joints must be a 6-element list")
        try:
            requested = np.asarray([float(v) for v in raw], dtype=np.float64)
        except (TypeError, ValueError):
            return self._record("move_arm_joints", vehicle, False, "joints must be numeric")
        if not np.all(np.isfinite(requested)):
            return self._record("move_arm_joints", vehicle, False, "joints must be finite")
        result = self.arm_cbf.filter_command(requested, self.arm_joints)
        self.arm_joints = result.command.copy()
        return self._record(
            "move_arm_joints",
            vehicle,
            True,
            "cbf_projected" if result.modified else "ok",
            {
                "joints": [round(float(v), 5) for v in result.command],
                "cbf_modified": result.modified,
                "table_barrier_active": result.table_barrier_active,
                "min_clearance_m": round(result.min_clearance_m, 4),
            },
        )

    def tool_schemas(self) -> list[dict[str, Any]]:
        """Return JSON-schema tool definitions consumable by RAI / LLM agents."""
        return [
            {
                "name": "goto_waypoint",
                "description": "Navigate an aerial or ground vehicle to a geofenced local waypoint.",
                "parameters": {"vehicle": "str", "x_m": "float", "y_m": "float", "z_m": "float", "speed_mps": "float"},
            },
            {
                "name": "set_loiter",
                "description": "Hold position / loiter for up to 600 seconds.",
                "parameters": {"vehicle": "str", "duration_s": "float"},
            },
            {
                "name": "track_target",
                "description": "Command passive target observation/tracking (never fires).",
                "parameters": {"vehicle": "str", "target_id": "str", "mode": "centered|slant|observe"},
            },
            {
                "name": "move_arm_joints",
                "description": "Send a 6-DOF SO-101 joint target through the table-clearance CBF shield.",
                "parameters": {"vehicle": "so101", "joints": "list[float] (len 6)"},
            },
            {
                "name": "trigger_estop",
                "description": "Engage or release the bridge e-stop interlock.",
                "parameters": {"vehicle": "str", "engage": "bool"},
            },
        ]


def main() -> None:
    bridge = VehicleMissionBridge()
    print(json.dumps({"tools": bridge.tool_schemas(), "policy": asdict(bridge.policy)}, indent=2))


if __name__ == "__main__":
    main()
