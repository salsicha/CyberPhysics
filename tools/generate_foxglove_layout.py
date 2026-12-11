#!/usr/bin/env python3
"""Generate Foxglove Studio inspection layouts from systems/sensor_readiness_matrix.yaml.

Creates a ready-to-import JSON layout with 3D scene, camera image panel (when
the platform publishes an Image topic), diagnostic/telemetry plot, and raw
topic inspector so failed simulation or HIL runs can be inspected immediately
without rebuilding a launch graph.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_MATRIX = REPO_ROOT / "systems" / "sensor_readiness_matrix.yaml"


def load_matrix(path: Path = DEFAULT_MATRIX) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or "platforms" not in data:
        raise ValueError(f"Invalid sensor readiness matrix: {path}")
    return data


def build_foxglove_layout(platform: str, matrix: dict[str, Any] | None = None) -> dict[str, Any]:
    data = matrix if matrix is not None else load_matrix()
    platforms = data["platforms"]
    if platform not in platforms:
        raise KeyError(f"Unknown platform '{platform}'. Available: {', '.join(sorted(platforms))}")
    spec = platforms[platform]
    sensors = spec.get("sensors", [])
    actuators = spec.get("actuators", [])

    image_topics = [s["topic"] for s in sensors if "Image" in s.get("msg_type", "")]
    odom_topics = [
        s["topic"] for s in sensors + actuators if "Odometry" in s.get("msg_type", "")
    ]
    raw_topic = actuators[0]["topic"] if actuators else (sensors[0]["topic"] if sensors else "/rosout")
    plot_paths = [f"{t}.pose.pose.position.z" for t in odom_topics[:2]]
    if not plot_paths and sensors:
        plot_paths = [f"{sensors[0]['topic']}.header.stamp.sec"]

    config_by_id: dict[str, Any] = {
        "3D!main": {
            "followTf": sensors[0].get("frame_id", "base_link") if sensors else "base_link",
            "topics": {s["topic"]: {"visible": True} for s in sensors},
        },
        "Plot!telemetry": {
            "title": f"{platform} telemetry",
            "paths": [{"value": p, "enabled": True} for p in plot_paths],
            "showXAxisLabels": True,
        },
        "RawMessages!actuator": {
            "topicPath": raw_topic,
            "diffEnabled": False,
        },
    }

    if image_topics:
        config_by_id["Image!camera"] = {
            "imageMode": {"imageTopic": image_topics[0]},
        }
        right_split: Any = {
            "direction": "column",
            "first": "Image!camera",
            "second": {
                "direction": "column",
                "first": "Plot!telemetry",
                "second": "RawMessages!actuator",
                "splitPercentage": 55,
            },
            "splitPercentage": 45,
        }
    else:
        right_split = {
            "direction": "column",
            "first": "Plot!telemetry",
            "second": "RawMessages!actuator",
            "splitPercentage": 55,
        }

    return {
        "name": f"CyberPhysics - {platform}",
        "configById": config_by_id,
        "globalVariables": {"platform": platform},
        "userNodes": {},
        "playbackConfig": {"speed": 1.0},
        "layout": {
            "direction": "row",
            "first": "3D!main",
            "second": right_split,
            "splitPercentage": 55,
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--platform", required=True, help="Platform key from sensor_readiness_matrix.yaml")
    parser.add_argument("--matrix", type=Path, default=DEFAULT_MATRIX)
    parser.add_argument("--output", type=Path, default=None, help="Output JSON path (stdout if omitted)")
    args = parser.parse_args(argv)

    layout = build_foxglove_layout(args.platform, load_matrix(args.matrix))
    encoded = json.dumps(layout, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded)
    else:
        print(encoded)
    return 0


if __name__ == "__main__":
    sys.exit(main())
