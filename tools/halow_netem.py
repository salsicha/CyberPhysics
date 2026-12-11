#!/usr/bin/env python3
"""Wi-Fi HaLow (IEEE 802.11ah) link-impairment shaper using Linux ``tc``.

Models the sub-GHz HaLowLink 2 radio described in ``hardware/ground_station.md``
so HIL and simulation stacks can be tested under realistic field bandwidth caps,
jitter, packet loss, and intermittent stalls before outdoor flight.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class HaLowProfile:
    """Network shaping parameters for one Wi-Fi HaLow link regime."""

    name: str
    description: str
    rate_kbit: int
    burst_kbit: int
    delay_ms: float
    jitter_ms: float
    loss_pct: float
    loss_correlation_pct: float = 25.0
    duplicate_pct: float = 0.0
    reorder_pct: float = 0.0
    limit_packets: int = 1000


PROFILES: dict[str, HaLowProfile] = {
    "close": HaLowProfile(
        name="close",
        description="Line-of-sight 50-150 m (4/8 MHz HaLow channel, strong SNR)",
        rate_kbit=8000,
        burst_kbit=64,
        delay_ms=15.0,
        jitter_ms=5.0,
        loss_pct=0.2,
    ),
    "medium": HaLowProfile(
        name="medium",
        description="Typical field range 250-500 m (2/4 MHz channel, moderate foliage)",
        rate_kbit=3000,
        burst_kbit=32,
        delay_ms=45.0,
        jitter_ms=18.0,
        loss_pct=1.0,
        reorder_pct=0.2,
    ),
    "edge": HaLowProfile(
        name="edge",
        description="Near link edge 700-1000 m (1/2 MHz channel, heavy attenuation)",
        rate_kbit=1000,
        burst_kbit=16,
        delay_ms=120.0,
        jitter_ms=55.0,
        loss_pct=3.5,
        loss_correlation_pct=35.0,
        reorder_pct=0.5,
    ),
    "stall": HaLowProfile(
        name="stall",
        description="Severely degraded link reproducing multi-second field fade",
        rate_kbit=400,
        burst_kbit=16,
        delay_ms=350.0,
        jitter_ms=220.0,
        loss_pct=10.0,
        loss_correlation_pct=50.0,
        reorder_pct=1.0,
    ),
}


def build_apply_commands(
    interface: str,
    profile: HaLowProfile,
    target_ip: str | None = None,
) -> list[list[str]]:
    """Build ``tc`` commands applying ``profile`` to ``interface``.

    When ``target_ip`` is set, only traffic destined for that IP is routed into
    the impaired band (using a ``prio`` root qdisc so SSH/management traffic to
    other peers is untouched). Otherwise the whole interface is shaped with
    ``tbf`` + child ``netem``.
    """
    if not interface or any(ch.isspace() for ch in interface):
        raise ValueError(f"Invalid network interface name: {interface!r}")
    if profile.rate_kbit <= 0 or profile.delay_ms < 0 or not (0.0 <= profile.loss_pct <= 100.0):
        raise ValueError(f"Invalid HaLow profile parameters: {profile}")

    netem_args = [
        "netem",
        "limit", str(profile.limit_packets),
        "delay", f"{profile.delay_ms:g}ms", f"{profile.jitter_ms:g}ms", "distribution", "normal",
        "loss", f"{profile.loss_pct:g}%", f"{profile.loss_correlation_pct:g}%",
    ]
    if profile.duplicate_pct > 0.0:
        netem_args.extend(["duplicate", f"{profile.duplicate_pct:g}%"])
    if profile.reorder_pct > 0.0:
        netem_args.extend(["reorder", f"{profile.reorder_pct:g}%", "50%"])

    tbf_args = [
        "tbf",
        "rate", f"{profile.rate_kbit}kbit",
        "burst", f"{profile.burst_kbit}kbit",
        "latency", "400ms",
    ]

    if target_ip:
        return [
            ["tc", "qdisc", "replace", "dev", interface, "root", "handle", "1:", "prio", "bands", "3"],
            ["tc", "qdisc", "replace", "dev", interface, "parent", "1:3", "handle", "30:", *tbf_args],
            ["tc", "qdisc", "replace", "dev", interface, "parent", "30:1", "handle", "31:", *netem_args],
            [
                "tc", "filter", "replace", "dev", interface, "protocol", "ip",
                "parent", "1:0", "prio", "3", "u32", "match", "ip", "dst", f"{target_ip}/32",
                "flowid", "1:3",
            ],
        ]

    return [
        ["tc", "qdisc", "replace", "dev", interface, "root", "handle", "1:", *tbf_args],
        ["tc", "qdisc", "replace", "dev", interface, "parent", "1:1", "handle", "10:", *netem_args],
    ]


def build_clear_commands(interface: str) -> list[list[str]]:
    if not interface or any(ch.isspace() for ch in interface):
        raise ValueError(f"Invalid network interface name: {interface!r}")
    return [["tc", "qdisc", "del", "dev", interface, "root"]]


def execute_commands(commands: list[list[str]], dry_run: bool = False) -> int:
    for cmd in commands:
        print("+", " ".join(cmd))
        if not dry_run:
            proc = subprocess.run(cmd, check=False)
            if proc.returncode != 0:
                return proc.returncode
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)

    sub.add_parser("list", help="Print built-in HaLow link profiles as JSON")

    p_apply = sub.add_parser("apply", help="Apply a HaLow profile to an interface")
    p_apply.add_argument("--interface", required=True, help="Linux interface (e.g. eth0, lo)")
    p_apply.add_argument("--profile", choices=sorted(PROFILES), default="medium")
    p_apply.add_argument("--target-ip", default=None, help="Limit shaping to a single peer IPv4")
    p_apply.add_argument("--dry-run", action="store_true", help="Print tc commands without executing")

    p_clear = sub.add_parser("clear", help="Remove root qdisc from an interface")
    p_clear.add_argument("--interface", required=True)
    p_clear.add_argument("--dry-run", action="store_true")

    args = parser.parse_args(argv)
    if args.action == "list":
        print(json.dumps({k: asdict(v) for k, v in PROFILES.items()}, indent=2))
        return 0
    if args.action == "apply":
        cmds = build_apply_commands(args.interface, PROFILES[args.profile], target_ip=args.target_ip)
        return execute_commands(cmds, dry_run=args.dry_run)
    if args.action == "clear":
        cmds = build_clear_commands(args.interface)
        return execute_commands(cmds, dry_run=args.dry_run)
    return 2


if __name__ == "__main__":
    sys.exit(main())
