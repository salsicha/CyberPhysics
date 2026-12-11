#!/usr/bin/env python3
"""Runtime pre-flight diagnostics for CyberPhysics companion computers.

Checks the field failure modes surfaced during hardware and HIL testing
(``tools/aerodrone_hil_test.md``, ``applications/oak1/README.md``,
``applications/jetson.md``):
- Raspberry Pi thermal / under-voltage throttling (``vcgencmd get_throttled``).
- OAK-1 USB link speed (detecting USB 2 480 Mb/s fallback vs USB 3 5000+ Mb/s).
- MAVROS TIMESYNC round-trip time and clock-offset convergence.
- Camera-to-IMU / odometry timestamp skew bounds.
- Host socket buffer limits (4 MiB minimum for DDS fallback) and Zenoh router
  TCP reachability.
- Docker image architecture alignment with the host CPU.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import socket
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

# Raspberry Pi firmware get_throttled bit definitions.
THROTTLE_BITS = {
    0: "under_voltage_now",
    1: "arm_freq_capped_now",
    2: "currently_throttled",
    3: "soft_temp_limit_now",
    16: "under_voltage_occurred",
    17: "arm_freq_capped_occurred",
    18: "throttling_occurred",
    19: "soft_temp_limit_occurred",
}

MIN_DDS_SOCKET_BYTES = 4 * 1024 * 1024
OAK1_USB_VENDOR_IDS = {"03e7"}  # Intel Movidius / Luxonis Myriad X


@dataclass(frozen=True)
class CheckResult:
    name: str
    status: str  # "pass", "warn", "fail", "skip"
    detail: str
    value: Any = None


def decode_vcgencmd_throttled(raw: str) -> dict[str, Any]:
    """Decode ``vcgencmd get_throttled`` output such as ``throttled=0x50000``."""
    text = raw.strip()
    if "=" in text:
        text = text.split("=", 1)[1].strip()
    mask = int(text, 0)
    active = [name for bit, name in THROTTLE_BITS.items() if bit < 16 and (mask & (1 << bit))]
    historical = [name for bit, name in THROTTLE_BITS.items() if bit >= 16 and (mask & (1 << bit))]
    return {
        "mask": hex(mask),
        "active": active,
        "historical": historical,
        "ok_now": not active,
    }


def check_thermal_throttling(raw_output: str | None = None) -> CheckResult:
    if raw_output is None:
        try:
            proc = subprocess.run(
                ["vcgencmd", "get_throttled"],
                capture_output=True, text=True, timeout=3, check=False,
            )
            if proc.returncode != 0:
                return CheckResult("thermal_throttling", "skip", "vcgencmd unavailable")
            raw_output = proc.stdout
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return CheckResult("thermal_throttling", "skip", "vcgencmd unavailable")
    decoded = decode_vcgencmd_throttled(raw_output)
    if decoded["active"]:
        return CheckResult(
            "thermal_throttling", "fail",
            f"Active Pi throttling/power flags: {', '.join(decoded['active'])}",
            decoded,
        )
    if decoded["historical"]:
        return CheckResult(
            "thermal_throttling", "warn",
            f"Historical Pi throttling since boot: {', '.join(decoded['historical'])}",
            decoded,
        )
    return CheckResult("thermal_throttling", "pass", "No thermal or power throttling", decoded)


def check_oak1_usb_speed(sysfs_usb_root: Path = Path("/sys/bus/usb/devices")) -> CheckResult:
    """Inspect USB sysfs for a Luxonis/Movidius OAK-1 and verify USB 3 (>= 5000 Mb/s)."""
    if not sysfs_usb_root.is_dir():
        return CheckResult("oak1_usb_speed", "skip", f"{sysfs_usb_root} not present")
    found: list[dict[str, Any]] = []
    for dev in sorted(sysfs_usb_root.iterdir()):
        vid_path = dev / "idVendor"
        speed_path = dev / "speed"
        if not (vid_path.is_file() and speed_path.is_file()):
            continue
        vid = vid_path.read_text().strip().lower()
        if vid in OAK1_USB_VENDOR_IDS:
            speed_mbps = float(speed_path.read_text().strip())
            found.append({"device": dev.name, "vendor": vid, "speed_mbps": speed_mbps})
    if not found:
        return CheckResult("oak1_usb_speed", "skip", "No OAK-1 (03e7) USB device detected")
    best = max(found, key=lambda d: d["speed_mbps"])
    if best["speed_mbps"] >= 5000.0:
        return CheckResult(
            "oak1_usb_speed", "pass",
            f"OAK-1 {best['device']} negotiated USB 3 ({best['speed_mbps']:.0f} Mb/s)",
            best,
        )
    return CheckResult(
        "oak1_usb_speed", "warn",
        f"OAK-1 {best['device']} fell back to USB 2 ({best['speed_mbps']:.0f} Mb/s; expected >= 5000 Mb/s)",
        best,
    )


def evaluate_timesync(
    rtt_ms: float,
    offset_ms: float,
    max_rtt_ms: float = 10.0,
    max_offset_ms: float = 25.0,
) -> CheckResult:
    """Validate MAVROS TIMESYNC RTT and clock offset against thresholds."""
    info = {"rtt_ms": rtt_ms, "offset_ms": offset_ms}
    if rtt_ms > max_rtt_ms:
        return CheckResult(
            "mavros_timesync", "fail",
            f"TIMESYNC RTT {rtt_ms:.1f} ms exceeds {max_rtt_ms:.1f} ms gate",
            info,
        )
    if abs(offset_ms) > max_offset_ms:
        return CheckResult(
            "mavros_timesync", "warn",
            f"TIMESYNC offset {offset_ms:+.1f} ms exceeds ±{max_offset_ms:.1f} ms",
            info,
        )
    return CheckResult(
        "mavros_timesync", "pass",
        f"TIMESYNC converged (RTT {rtt_ms:.1f} ms, offset {offset_ms:+.1f} ms)",
        info,
    )


def evaluate_camera_stamp_skew(
    skew_ms: float,
    max_skew_ms: float = 25.0,
) -> CheckResult:
    """Verify camera-to-odometry timestamp skew stays below the hover-rocking threshold."""
    if abs(skew_ms) > max_skew_ms:
        return CheckResult(
            "camera_stamp_skew", "fail",
            f"Camera-to-odometry skew {skew_ms:+.1f} ms exceeds ±{max_skew_ms:.1f} ms",
            {"skew_ms": skew_ms},
        )
    return CheckResult(
        "camera_stamp_skew", "pass",
        f"Camera-to-odometry skew {skew_ms:+.1f} ms within ±{max_skew_ms:.1f} ms",
        {"skew_ms": skew_ms},
    )


def check_socket_buffers(proc_sys_net_core: Path = Path("/proc/sys/net/core")) -> CheckResult:
    rmem_p = proc_sys_net_core / "rmem_max"
    wmem_p = proc_sys_net_core / "wmem_max"
    if not (rmem_p.is_file() and wmem_p.is_file()):
        return CheckResult("socket_buffers", "skip", "sysctl net/core files not present")
    rmem = int(rmem_p.read_text().strip())
    wmem = int(wmem_p.read_text().strip())
    info = {"rmem_max": rmem, "wmem_max": wmem}
    if rmem < MIN_DDS_SOCKET_BYTES or wmem < MIN_DDS_SOCKET_BYTES:
        return CheckResult(
            "socket_buffers", "warn",
            f"rmem_max={rmem}, wmem_max={wmem} below {MIN_DDS_SOCKET_BYTES} B (run tools/configure_dds_buffers.py)",
            info,
        )
    return CheckResult("socket_buffers", "pass", f"rmem_max={rmem}, wmem_max={wmem}", info)


def check_zenoh_router(endpoint: str | None, timeout_s: float = 1.0) -> CheckResult:
    if not endpoint:
        return CheckResult("zenoh_router", "skip", "No Zenoh router endpoint configured")
    host, _, port_s = endpoint.rpartition(":")
    if not host or not port_s.isdigit():
        return CheckResult("zenoh_router", "fail", f"Malformed endpoint: {endpoint}")
    port = int(port_s)
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return CheckResult("zenoh_router", "pass", f"Zenoh router reachable at {host}:{port}")
    except OSError as exc:
        return CheckResult("zenoh_router", "fail", f"Cannot reach Zenoh router {host}:{port}: {exc}")


def check_host_arch(expected_tag: str | None = None) -> CheckResult:
    machine = platform.machine().lower()
    arch = "arm64" if machine in {"aarch64", "arm64"} else "amd64" if machine in {"x86_64", "amd64"} else machine
    expected = expected_tag or os.environ.get("CYBERPHYSICS_TAG", "")
    if expected in {"arm64", "latest"}:
        want = "arm64" if expected == "arm64" else "amd64"
        if arch != want:
            return CheckResult(
                "host_architecture", "fail",
                f"Host is {arch} but CYBERPHYSICS_TAG={expected} expects {want}",
                {"host": arch, "tag": expected},
            )
    return CheckResult("host_architecture", "pass", f"Host arch {arch} matches tag '{expected or 'auto'}'", {"host": arch})


def run_preflight(
    expected_tag: str | None = None,
    zenoh_endpoint: str | None = None,
    timesync_rtt_ms: float | None = None,
    timesync_offset_ms: float | None = None,
    camera_skew_ms: float | None = None,
    strict_warnings: bool = False,
) -> tuple[dict[str, Any], int]:
    results = [
        check_host_arch(expected_tag),
        check_socket_buffers(),
        check_thermal_throttling(),
        check_oak1_usb_speed(),
        check_zenoh_router(zenoh_endpoint),
    ]
    if timesync_rtt_ms is not None and timesync_offset_ms is not None:
        results.append(evaluate_timesync(timesync_rtt_ms, timesync_offset_ms))
    if camera_skew_ms is not None:
        results.append(evaluate_camera_stamp_skew(camera_skew_ms))

    fails = [r for r in results if r.status == "fail"]
    warns = [r for r in results if r.status == "warn"]
    ready = (not fails) and (not warns if strict_warnings else True)
    report = {
        "ready": ready,
        "fail_count": len(fails),
        "warn_count": len(warns),
        "checks": [asdict(r) for r in results],
    }
    return report, 0 if ready else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", default=None, help="Expected CYBERPHYSICS_TAG (latest or arm64)")
    parser.add_argument("--zenoh-router", default=None, help="host:port of Zenoh router to probe")
    parser.add_argument("--timesync-rtt-ms", type=float, default=None)
    parser.add_argument("--timesync-offset-ms", type=float, default=None)
    parser.add_argument("--camera-skew-ms", type=float, default=None)
    parser.add_argument("--strict", action="store_true", help="Treat warnings as failures")
    parser.add_argument("--json", action="store_true", help="Emit JSON report")
    args = parser.parse_args(argv)

    report, rc = run_preflight(
        expected_tag=args.tag,
        zenoh_endpoint=args.zenoh_router,
        timesync_rtt_ms=args.timesync_rtt_ms,
        timesync_offset_ms=args.timesync_offset_ms,
        camera_skew_ms=args.camera_skew_ms,
        strict_warnings=args.strict,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        for item in report["checks"]:
            print(f"{item['status'].upper():4s}  {item['name']}: {item['detail']}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
