"""Unit tests for Section 1 stack improvements:
- WildNav AKAZE & ONNX_LIGHTGLUE backends, 0.4 Hz lite match rate, HIL /clock isolation
- SO-101 table-clearance CBFSafetyFilter
- Multi-run statistical trial runner (tools/run_sim_trials.py)
- Wi-Fi HaLow link shaper (tools/halow_netem.py)
- Pre-flight diagnostics & deployment helper (tools/preflight_check.py, deploy_vehicle.py)
"""
from __future__ import annotations

import json
import socket
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from conftest import REPO, load_script


def test_wildnav_akaze_and_onnx_validation(tmp_path):
    from wildnav_pkg.satellite_cache import SatelliteTileCache

    cache = SatelliteTileCache(
        str(tmp_path / "akaze"), "synthetic://test", 18, feature_backend="AKAZE", max_features=300
    )
    assert cache.feature_backend == "AKAZE"
    assert cache.norm == cv2.NORM_HAMMING

    # Rich textured synthetic image should yield AKAZE keypoints & descriptors.
    rng = np.random.default_rng(7)
    img = np.zeros((256, 256), dtype=np.uint8)
    for _ in range(40):
        x, y = int(rng.integers(20, 236)), int(rng.integers(20, 236))
        cv2.circle(img, (x, y), int(rng.integers(5, 16)), int(rng.integers(120, 255)), -1)
    pts, desc = cache.describe(img)
    assert desc is not None and len(pts) >= 4
    assert len(pts) <= 300

    with pytest.raises(ValueError, match="matcher_model_path"):
        SatelliteTileCache(str(tmp_path / "onnx"), "synthetic://test", 18, feature_backend="ONNX_LIGHTGLUE")


def test_launch_files_and_hil_clock_isolation():
    dem_launch = (REPO / "applications/demnav/src/demnav_pkg/launch/demnav.launch.py").read_text()
    wild_launch = (REPO / "applications/wildnav/src/wildnav_pkg/launch/wildnav.launch.py").read_text()
    assert "'sim_clock_topic'" in dem_launch
    assert "'sim_clock_topic'" in wild_launch
    assert "'matcher_model_path'" in wild_launch

    for rel in ("compositions/blueos_nav_core.yaml", "tools/aerodrone_hil_pi.yaml"):
        cfg = yaml.safe_load((REPO / rel).read_text())["services"]
        assert "sim_clock_topic:=${SIM_CLOCK_TOPIC:-''}" in cfg["demnav"]["command"]
        assert "sim_clock_topic:=${SIM_CLOCK_TOPIC:-''}" in cfg["wildnav"]["command"]
        assert "match_rate_hz:=${WILDNAV_RATE_HZ:-0.4}" in cfg["wildnav"]["command"]


def test_so101_cbf_safety_filter_prevents_table_collisions():
    so101_dir = str(REPO / "applications/so101/scripts")
    if so101_dir not in sys.path:
        sys.path.insert(0, so101_dir)
    from cbf_safety_filter import CBFSafetyFilter

    cbf = CBFSafetyFilter(table_clearance_m=0.02, max_reach_m=0.38)
    q = np.zeros(6, dtype=np.float64)
    # Repeatedly push the arm aggressively downward past the tabletop and past limits.
    adversarial = np.array([0.0, 2.5, 3.5, 2.5, 0.0, 0.08], dtype=np.float64)
    any_barrier = False
    for _ in range(100):
        res = cbf.filter_command(adversarial, q, max_joint_step=0.08)
        q = res.command
        any_barrier = any_barrier or res.table_barrier_active
        assert res.joint_limit_active
        assert np.all(q >= cbf.lower - 1e-9) and np.all(q <= cbf.upper + 1e-9)
        assert res.min_clearance_m >= -1e-4
        assert res.ee_xyz[2] >= cbf.min_safe_z - 1e-4
    assert any_barrier

    with pytest.raises(ValueError, match="finite"):
        cbf.filter_command(np.array([np.nan, 0, 0, 0, 0, 0]), np.zeros(6))


def test_run_sim_trials_aggregation_and_dry_run(tmp_path):
    mod = load_script(REPO / "tools/run_sim_trials.py", "run_sim_trials_test")
    lo, hi = mod.wilson_interval(4, 5)
    assert 0.35 < lo < 0.8 < hi < 1.0

    # Run a fast real python command writing per-trial summary.json.
    cmd = [
        sys.executable,
        "-c",
        (
            "import json, pathlib, sys; "
            "p = pathlib.Path(sys.argv[1]) / 'summary.json'; "
            "seed = int(sys.argv[2]); "
            "p.write_text(json.dumps({'fused': {'median_m': 5.0 + seed % 3}, 'ok': True})); "
            "sys.exit(0 if seed != 102 else 1)"
        ),
        "{output}",
        "{seed}",
    ]
    summary, rc = mod.run_batch(
        suite="custom_test",
        count=4,
        base_seed=100,
        output_root=tmp_path / "batch",
        command_template=cmd,
        min_pass_rate=0.75,
    )
    assert rc == 0
    assert summary["passed_trials"] == 3
    assert summary["failed_trials"] == 1
    assert summary["metrics"]["fused.median_m"]["count"] == 4
    assert (tmp_path / "batch/trials_summary.json").is_file()
    assert (tmp_path / "batch/trials_summary.md").is_file()
    md = (tmp_path / "batch/trials_summary.md").read_text()
    assert "75.0%" in md and "fused.median_m" in md


def test_halow_netem_profiles_and_commands():
    mod = load_script(REPO / "tools/halow_netem.py", "halow_netem_test")
    assert {"close", "medium", "edge", "stall"} <= set(mod.PROFILES)

    cmds = mod.build_apply_commands("eth0", mod.PROFILES["medium"])
    assert len(cmds) == 2
    assert "3000kbit" in cmds[0] and "45ms" in cmds[1]

    targeted = mod.build_apply_commands("eth0", mod.PROFILES["edge"], target_ip="10.0.0.2")
    assert len(targeted) == 4
    assert "prio" in targeted[0] and "10.0.0.2/32" in targeted[3]

    assert mod.build_clear_commands("eth0") == [["tc", "qdisc", "del", "dev", "eth0", "root"]]
    with pytest.raises(ValueError):
        mod.build_apply_commands("bad iface", mod.PROFILES["close"])


def test_preflight_checks_and_deploy_plan(tmp_path):
    pre = load_script(REPO / "tools/preflight_check.py", "preflight_check_test")
    assert pre.decode_vcgencmd_throttled("throttled=0x0")["ok_now"] is True
    assert pre.check_thermal_throttling("throttled=0x0").status == "pass"
    assert pre.check_thermal_throttling("throttled=0x50000").status == "warn"
    assert pre.check_thermal_throttling("throttled=0x50005").status == "fail"

    # Simulated sysfs USB tree: USB 2 fallback -> warn; USB 3 -> pass.
    usb_root = tmp_path / "usb"
    dev2 = usb_root / "1-1"
    dev2.mkdir(parents=True)
    (dev2 / "idVendor").write_text("03e7\n")
    (dev2 / "speed").write_text("480\n")
    assert pre.check_oak1_usb_speed(usb_root).status == "warn"

    dev3 = usb_root / "2-1"
    dev3.mkdir(parents=True)
    (dev3 / "idVendor").write_text("03e7\n")
    (dev3 / "speed").write_text("5000\n")
    assert pre.check_oak1_usb_speed(usb_root).status == "pass"

    assert pre.evaluate_timesync(2.5, 4.0).status == "pass"
    assert pre.evaluate_timesync(25.0, 4.0).status == "fail"
    assert pre.evaluate_camera_stamp_skew(10.0).status == "pass"
    assert pre.evaluate_camera_stamp_skew(-50.0).status == "fail"

    # Live loopback TCP probe for check_zenoh_router.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        port = srv.getsockname()[1]
        assert pre.check_zenoh_router(f"127.0.0.1:{port}").status == "pass"

    dep = load_script(REPO / "tools/deploy_vehicle.py", "deploy_vehicle_test")
    plan = dep.build_deploy_plan("aerodrone", "pi@192.168.1.193", pull_images=True, start=True)
    flat = [" ".join(c) for c in plan]
    assert any("rsync" in line and "systems/aerodrone/" in line for line in flat)
    assert any("preflight_check.py --tag arm64" in line for line in flat)
    assert any("compositions/aerodrone_hardware.yaml" in line and "up -d" in line for line in flat)
