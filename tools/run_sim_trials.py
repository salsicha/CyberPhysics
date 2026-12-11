#!/usr/bin/env python3
"""Multi-run statistical regression runner for CyberPhysics simulation and HIL tests.

Single-run passes can hide intermittent failures (for example the slant-tracking
spread or occasional GPS-denied timeouts noted in tools/aerodrone_hil_test.md).
This runner executes N seeded trials of a named suite or custom command, parses
each run's JSON summary report, computes pass rate with a 95% Wilson confidence
interval and per-metric min/median/p95/max distributions, and writes compact
JSON and Markdown reports under ``generated/``.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent

SUITES: dict[str, dict[str, Any]] = {
    "aerodrone_hil_mission": {
        "cmd": ["tools/aerodrone_hil_test.sh", "mission"],
        "output_env": "HIL_OUTPUT",
        "metrics_file": "hil_summary.json",
    },
    "aerodrone_hil_gps_denied": {
        "cmd": ["tools/aerodrone_hil_test.sh", "gps_denied"],
        "output_env": "HIL_OUTPUT",
        "metrics_file": "hil_summary.json",
    },
    "aerodrone_hil_tracking": {
        "cmd": ["tools/aerodrone_hil_test.sh", "tracking"],
        "output_env": "HIL_OUTPUT",
        "metrics_file": "hil_summary.json",
    },
    "aerodrone_hil_fire": {
        "cmd": ["tools/aerodrone_hil_test.sh", "fire"],
        "output_env": "HIL_OUTPUT",
        "metrics_file": "hil_summary.json",
    },
    "gps_denied_gazebo": {
        "cmd": ["tools/gps_denied_sim_test.sh", "gazebo"],
        "output_env": "GPS_DENIED_OUTPUT",
        "metrics_file": "summary.json",
    },
    "tracking_gazebo": {
        "cmd": ["tools/tracking_sim_test.sh", "gazebo"],
        "output_env": "TRACKING_OUTPUT",
        "metrics_file": "summary.json",
    },
    "racecar_turret_isaac": {
        "cmd": ["tools/racecar_turret_isaac_test.sh"],
        "output_env": "RACECAR_TURRET_OUTPUT",
        "metrics_file": "summary.json",
    },
}


def percentile(values: list[float], pct: float) -> float:
    """Nearest-rank percentile matching tools/gps_denied_sim_scorer.py."""
    if not values:
        raise ValueError("percentile requires at least one value")
    ordered = sorted(values)
    if pct <= 0.0:
        return ordered[0]
    if pct >= 100.0:
        return ordered[-1]
    rank = max(1, math.ceil((pct / 100.0) * len(ordered)))
    return ordered[rank - 1]


def wilson_interval(successes: int, total: int, z: float = 1.959963984540054) -> tuple[float, float]:
    """95% Wilson score confidence interval for a binomial pass rate."""
    if total <= 0:
        return (0.0, 0.0)
    p = successes / total
    z2 = z * z
    denom = 1.0 + z2 / total
    center = (p + z2 / (2.0 * total)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z2 / (4.0 * total)) / total)) / denom
    return (max(0.0, center - half), min(1.0, center + half))


def flatten_numeric_metrics(payload: Any, prefix: str = "") -> dict[str, float]:
    """Extract finite numeric scalar fields from a nested JSON summary."""
    out: dict[str, float] = {}
    if isinstance(payload, dict):
        for key, value in payload.items():
            full_key = f"{prefix}.{key}" if prefix else str(key)
            out.update(flatten_numeric_metrics(value, full_key))
    elif isinstance(payload, (int, float)) and not isinstance(payload, bool):
        fval = float(payload)
        if math.isfinite(fval):
            out[prefix] = fval
    return out


def summarize_trials(suite: str, trials: list[dict[str, Any]]) -> dict[str, Any]:
    """Aggregate pass rates, durations, and per-metric distributions across trials."""
    total = len(trials)
    passed = sum(1 for t in trials if t.get("passed"))
    pass_rate = (passed / total) if total else 0.0
    ci_low, ci_high = wilson_interval(passed, total)

    metric_buckets: dict[str, list[float]] = {}
    durations: list[float] = []
    for trial in trials:
        if isinstance(trial.get("duration_s"), (int, float)):
            durations.append(float(trial["duration_s"]))
        for key, value in flatten_numeric_metrics(trial.get("metrics") or {}).items():
            metric_buckets.setdefault(key, []).append(value)

    metrics_summary: dict[str, dict[str, float | int]] = {}
    for key in sorted(metric_buckets):
        vals = metric_buckets[key]
        metrics_summary[key] = {
            "count": len(vals),
            "min": min(vals),
            "median": percentile(vals, 50.0),
            "p95": percentile(vals, 95.0),
            "max": max(vals),
        }

    return {
        "suite": suite,
        "total_trials": total,
        "passed_trials": passed,
        "failed_trials": total - passed,
        "pass_rate": pass_rate,
        "wilson_95ci": [ci_low, ci_high],
        "duration_s": {
            "min": min(durations) if durations else 0.0,
            "median": percentile(durations, 50.0) if durations else 0.0,
            "p95": percentile(durations, 95.0) if durations else 0.0,
            "max": max(durations) if durations else 0.0,
        },
        "metrics": metrics_summary,
        "trials": trials,
    }


def render_markdown(summary: dict[str, Any]) -> str:
    """Render a compact Markdown report for a multi-trial batch."""
    ci_lo, ci_hi = summary["wilson_95ci"]
    lines = [
        f"# Trial Summary: `{summary['suite']}`",
        "",
        f"- **Pass rate:** {summary['passed_trials']} / {summary['total_trials']} "
        f"({summary['pass_rate'] * 100.0:.1f}%, 95% Wilson CI: "
        f"{ci_lo * 100.0:.1f}%–{ci_hi * 100.0:.1f}%)",
        f"- **Duration (median / p95 / max):** "
        f"{summary['duration_s']['median']:.1f}s / "
        f"{summary['duration_s']['p95']:.1f}s / "
        f"{summary['duration_s']['max']:.1f}s",
        "",
        "## Per-Trial Outcomes",
        "",
        "| Trial | Seed | Status | Exit | Duration (s) | Output |",
        "|---:|---:|---|---:|---:|---|",
    ]
    for trial in summary["trials"]:
        status = "PASS" if trial.get("passed") else "FAIL"
        lines.append(
            f"| {trial['trial']} | {trial['seed']} | {status} | "
            f"{trial['returncode']} | {trial['duration_s']:.1f} | `{trial['output_dir']}` |"
        )

    if summary["metrics"]:
        lines.extend([
            "",
            "## Metric Distributions",
            "",
            "| Metric | n | Min | Median | p95 | Max |",
            "|---|---:|---:|---:|---:|---:|",
        ])
        for key, stats in summary["metrics"].items():
            lines.append(
                f"| `{key}` | {stats['count']} | {stats['min']:.4g} | "
                f"{stats['median']:.4g} | {stats['p95']:.4g} | {stats['max']:.4g} |"
            )
    return "\n".join(lines) + "\n"


def run_batch(
    suite: str,
    count: int,
    base_seed: int,
    output_root: Path,
    command_template: list[str] | None = None,
    metrics_file: str | None = None,
    min_pass_rate: float = 1.0,
    dry_run: bool = False,
) -> tuple[dict[str, Any], int]:
    """Execute ``count`` seeded trials and write JSON + Markdown summaries."""
    if count <= 0:
        raise ValueError("count must be positive")
    if command_template is None:
        if suite not in SUITES:
            raise ValueError(f"Unknown suite '{suite}'. Choose from: {', '.join(sorted(SUITES))}")
        spec = SUITES[suite]
        cmd_tpl = list(spec["cmd"])
        output_env = spec.get("output_env")
        metrics_name = metrics_file or spec["metrics_file"]
    else:
        cmd_tpl = list(command_template)
        output_env = None
        metrics_name = metrics_file or "summary.json"

    output_root.mkdir(parents=True, exist_ok=True)
    trials: list[dict[str, Any]] = []

    for idx in range(count):
        trial_num = idx + 1
        seed = base_seed + idx
        trial_dir = output_root / f"trial_{trial_num:03d}_seed_{seed}"
        trial_dir.mkdir(parents=True, exist_ok=True)
        cmd = [
            arg.replace("{trial}", str(trial_num))
            .replace("{seed}", str(seed))
            .replace("{output}", str(trial_dir))
            for arg in cmd_tpl
        ]
        env = os.environ.copy()
        env["SCENARIO_SEED"] = str(seed)
        env["TRIAL_INDEX"] = str(trial_num)
        if output_env:
            env[output_env] = str(trial_dir)

        started = time.monotonic()
        if dry_run:
            returncode = 0
        else:
            proc = subprocess.run(cmd, cwd=str(REPO_ROOT), env=env, check=False)
            returncode = proc.returncode
        duration = time.monotonic() - started

        metrics: dict[str, Any] = {}
        metrics_path = trial_dir / metrics_name
        if metrics_path.is_file():
            try:
                metrics = json.loads(metrics_path.read_text())
            except (OSError, json.JSONDecodeError):
                metrics = {}

        trials.append({
            "trial": trial_num,
            "seed": seed,
            "command": cmd,
            "returncode": returncode,
            "passed": returncode == 0,
            "duration_s": round(duration, 3),
            "output_dir": str(trial_dir),
            "metrics": metrics,
        })

    summary = summarize_trials(suite, trials)
    (output_root / "trials_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (output_root / "trials_summary.md").write_text(render_markdown(summary))
    exit_code = 0 if summary["pass_rate"] >= min_pass_rate else 1
    return summary, exit_code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", default="custom", help=f"Named suite ({', '.join(sorted(SUITES))}) or 'custom'")
    parser.add_argument("--trials", type=int, default=5, help="Number of seeded trials to run")
    parser.add_argument("--base-seed", type=int, default=100, help="Starting random seed")
    parser.add_argument("--output", type=Path, default=None, help="Output directory (defaults under generated/trials/)")
    parser.add_argument("--metrics-file", default=None, help="Per-trial JSON report filename")
    parser.add_argument("--min-pass-rate", type=float, default=0.8, help="Minimum pass rate [0..1] for exit 0")
    parser.add_argument("--dry-run", action="store_true", help="Plan trials without executing commands")
    parser.add_argument("command", nargs="*", help="Custom command template (use -- before flags)")
    args = parser.parse_args(argv)

    out_dir = args.output or (REPO_ROOT / "generated" / "trials" / f"{args.suite}_{int(time.time())}")
    summary, rc = run_batch(
        suite=args.suite,
        count=args.trials,
        base_seed=args.base_seed,
        output_root=out_dir,
        command_template=args.command or None,
        metrics_file=args.metrics_file,
        min_pass_rate=args.min_pass_rate,
        dry_run=args.dry_run,
    )
    print(render_markdown(summary))
    return rc


if __name__ == "__main__":
    sys.exit(main())
