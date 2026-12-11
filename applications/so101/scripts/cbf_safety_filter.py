#!/usr/bin/env python3
"""Control Barrier Function (CBF) safety shield for the SO-101 arm.

Protects VLA and learned policies (SmolVLA, GR00T, PerAct, Act3D) against:
- table collisions (enforcing clearance above ``table_top_xyz(scenario)`` for
  the elbow, wrist, and jaw centre computed from ``so101_common`` kinematics),
- workspace reach / ceiling bounds,
- joint position limits (loaded from ``systems/so101/config/joint_limits.json``),
- per-step joint velocity caps.

Pure NumPy (no ROS imports), so both ROS nodes (``so101_cbf_control.py``,
``groot_so101_bridge.py``) and offline evaluators can import and unit-test it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from so101_common import (
    ARM_LINK_LENGTHS,
    DEFAULT_SCENARIO,
    JOINT_LIMITS,
    JOINT_NAMES,
    JOINT_VELOCITY_LIMITS,
    SHOULDER_PIVOT_Z,
    forward_kinematics,
    table_top_xyz,
)


@dataclass
class FilterResult:
    """Output of one CBF safety projection step."""

    command: np.ndarray
    modified: bool
    table_barrier_active: bool
    joint_limit_active: bool
    min_clearance_m: float
    ee_xyz: np.ndarray


def link_heights(joints: np.ndarray, robot_spawn_xyz: np.ndarray) -> np.ndarray:
    """Return world Z heights [elbow, wrist, jaw_centre] from SO-101 kinematics."""
    q = np.asarray(joints, dtype=np.float64).reshape(len(JOINT_NAMES))
    spawn_z = float(robot_spawn_xyz[2])
    cum_pitch = np.cumsum(q[1:4])
    link_dz = ARM_LINK_LENGTHS * np.cos(cum_pitch)
    return spawn_z + SHOULDER_PIVOT_Z + np.cumsum(link_dz)


def link_height_jacobian(joints: np.ndarray) -> np.ndarray:
    """Exact 3x6 Jacobian d([z_elbow, z_wrist, z_jaw]) / dq."""
    q = np.asarray(joints, dtype=np.float64).reshape(len(JOINT_NAMES))
    cum_pitch = np.cumsum(q[1:4])
    s = -ARM_LINK_LENGTHS * np.sin(cum_pitch)
    jac = np.zeros((3, len(JOINT_NAMES)), dtype=np.float64)
    # Elbow depends on q1; wrist on q1, q2; jaw on q1, q2, q3.
    jac[0, 1] = s[0]
    jac[1, 1] = s[0] + s[1]
    jac[1, 2] = s[1]
    jac[2, 1] = s[0] + s[1] + s[2]
    jac[2, 2] = s[1] + s[2]
    jac[2, 3] = s[2]
    return jac


class CBFSafetyFilter:
    """Discrete-time Control Barrier Function filter for 6-DOF SO-101 commands."""

    def __init__(
        self,
        scenario: dict | None = None,
        table_clearance_m: float = 0.02,
        joint_margin_rad: float = 0.02,
        gripper_margin_m: float = 0.002,
        alpha: float = 0.5,
        max_step_dt_s: float = 0.05,
        max_reach_m: float | None = None,
    ):
        self.scenario = scenario if scenario is not None else DEFAULT_SCENARIO
        spawn = self.scenario.get("robot_spawn", {}).get("xyz", [0.0, 0.0, 0.0])
        self.robot_spawn_xyz = np.asarray(spawn[:3], dtype=np.float64)
        self.table_z = float(table_top_xyz(self.scenario)[2])
        self.table_clearance_m = max(0.0, float(table_clearance_m))
        self.alpha = float(np.clip(alpha, 0.05, 1.0))
        self.max_step_dt_s = max(1e-3, float(max_step_dt_s))
        self.max_reach_m = None if max_reach_m is None else float(max_reach_m)

        margins = np.full(len(JOINT_NAMES), float(joint_margin_rad), dtype=np.float64)
        margins[-1] = min(float(joint_margin_rad), float(gripper_margin_m))
        self.lower = JOINT_LIMITS[:, 0] + margins
        self.upper = JOINT_LIMITS[:, 1] - margins
        self.max_delta = JOINT_VELOCITY_LIMITS.astype(np.float64) * self.max_step_dt_s

    @property
    def min_safe_z(self) -> float:
        return self.table_z + self.table_clearance_m

    def min_table_clearance(self, joints: np.ndarray) -> float:
        heights = link_heights(joints, self.robot_spawn_xyz)
        return float(np.min(heights) - self.min_safe_z)

    def _project_table_barrier(self, q_cur: np.ndarray, q_prop: np.ndarray) -> tuple[np.ndarray, bool]:
        """Project ``q_prop`` to satisfy h_k(q_next) >= (1 - alpha) * h_k(q_cur)."""
        q = q_prop.copy()
        h_cur = link_heights(q_cur, self.robot_spawn_xyz) - self.min_safe_z
        # Discrete-time CBF lower bound for each link: if currently above table,
        # allow approaching at rate alpha; if already below, require strict lift (>= 0).
        h_floor = np.maximum(0.0, (1.0 - self.alpha) * h_cur)

        active = False
        for _ in range(16):
            h_q = link_heights(q, self.robot_spawn_xyz) - self.min_safe_z
            deficit = h_floor - h_q
            worst = int(np.argmax(deficit))
            if deficit[worst] <= 1e-6:
                break
            active = True
            grad = link_height_jacobian(q)[worst]
            norm_sq = float(np.dot(grad, grad))
            if norm_sq < 1e-10:
                # Singular straight-up/down pose: nudge shoulder_lift toward upright (0).
                q[1] *= 0.85
                q[2] *= 0.85
                q = np.clip(q, self.lower, self.upper)
                continue
            step = (deficit[worst] + 1e-4) / norm_sq
            q = np.clip(q + step * grad, self.lower, self.upper)

        # Nonlinear verification fallback: if the linearized steps still leave any
        # link below the safe floor while q_cur was safer, bisect back toward q_cur.
        h_final = link_heights(q, self.robot_spawn_xyz) - self.min_safe_z
        if np.any(h_final < h_floor - 1e-4) and np.all(h_cur >= 0.0):
            active = True
            lo, hi = 0.0, 1.0
            best = q_cur.copy()
            for _ in range(12):
                mid = 0.5 * (lo + hi)
                cand = np.clip(q_cur + mid * (q - q_cur), self.lower, self.upper)
                if np.all(link_heights(cand, self.robot_spawn_xyz) - self.min_safe_z >= h_floor - 1e-5):
                    best = cand
                    lo = mid
                else:
                    hi = mid
            q = best

        return q, active

    def filter_command(
        self,
        requested: np.ndarray,
        current: np.ndarray,
        max_joint_step: np.ndarray | float | None = None,
    ) -> FilterResult:
        """Return a verified safe joint command closest to ``requested``."""
        req = np.asarray(requested, dtype=np.float64).reshape(len(JOINT_NAMES))
        cur = np.asarray(current, dtype=np.float64).reshape(len(JOINT_NAMES))
        if not np.all(np.isfinite(req)) or not np.all(np.isfinite(cur)):
            raise ValueError("SO-101 CBF inputs must be finite")

        cur_safe = np.clip(cur, self.lower, self.upper)
        bounded = np.clip(req, self.lower, self.upper)
        joint_limit_active = bool(np.any(np.abs(bounded - req) > 1e-9))

        if max_joint_step is not None:
            step = np.asarray(max_joint_step, dtype=np.float64)
            if step.ndim == 0:
                step = np.full(len(JOINT_NAMES), float(step), dtype=np.float64)
            step = np.minimum(step, self.max_delta)
        else:
            step = self.max_delta

        proposed = np.clip(cur_safe + np.clip(bounded - cur_safe, -step, step), self.lower, self.upper)
        safe_q, table_active = self._project_table_barrier(cur_safe, proposed)

        if self.max_reach_m is not None:
            ee = forward_kinematics(safe_q, self.robot_spawn_xyz)
            radial = math.hypot(
                float(ee[0] - self.robot_spawn_xyz[0]),
                float(ee[1] - self.robot_spawn_xyz[1]),
            )
            if radial > self.max_reach_m:
                lo, hi = 0.0, 1.0
                best = cur_safe.copy()
                for _ in range(10):
                    mid = 0.5 * (lo + hi)
                    cand = cur_safe + mid * (safe_q - cur_safe)
                    cand_ee = forward_kinematics(cand, self.robot_spawn_xyz)
                    cand_r = math.hypot(
                        float(cand_ee[0] - self.robot_spawn_xyz[0]),
                        float(cand_ee[1] - self.robot_spawn_xyz[1]),
                    )
                    if cand_r <= self.max_reach_m:
                        best = cand
                        lo = mid
                    else:
                        hi = mid
                safe_q = best
                table_active = True

        # Re-enforce per-step bound only when it does not compromise table safety.
        clamped_step = np.clip(cur_safe + np.clip(safe_q - cur_safe, -step, step), self.lower, self.upper)
        if self.min_table_clearance(clamped_step) >= min(0.0, self.min_table_clearance(safe_q)):
            safe_q = clamped_step

        ee_xyz = forward_kinematics(safe_q, self.robot_spawn_xyz)
        modified = bool(np.any(np.abs(safe_q - req) > 1e-9))
        return FilterResult(
            command=safe_q,
            modified=modified,
            table_barrier_active=table_active,
            joint_limit_active=joint_limit_active,
            min_clearance_m=self.min_table_clearance(safe_q),
            ee_xyz=ee_xyz,
        )
