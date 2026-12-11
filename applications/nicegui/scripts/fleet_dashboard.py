#!/usr/bin/env python3
"""Unified multi-vehicle NiceGUI ground station dashboard for CyberPhysics.

Aggregates health, telemetry, alerts, and e-stop controls across all vehicles
connected on the shared Wi-Fi HaLow / Zenoh network.
"""
from __future__ import annotations

import json
import os
import threading
import time

from fleet_dashboard_logic import FleetRegistry


def _start_ros_bridge(registry: FleetRegistry) -> None:  # pragma: no cover - requires ROS 2
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool, String
    except ImportError:
        return

    def _spin() -> None:
        rclpy.init()

        class FleetDashboardNode(Node):
            def __init__(self) -> None:
                super().__init__("cyberphysics_fleet_dashboard")
                self.estop_pub = self.create_publisher(Bool, "/team/emergency_stop", 10)
                self.create_subscription(String, "/fleet/telemetry", self._on_telemetry, 20)
                self.create_timer(0.5, self._publish_estop)

            def _on_telemetry(self, msg: String) -> None:
                try:
                    data = json.loads(msg.data)
                except json.JSONDecodeError:
                    return
                vid = str(data.pop("vehicle_id", "")).strip()
                if vid:
                    registry.update(vid, time.monotonic(), **data)

            def _publish_estop(self) -> None:
                out = Bool()
                out.data = registry.global_estop
                self.estop_pub.publish(out)

        node = FleetDashboardNode()
        try:
            rclpy.spin(node)
        except Exception:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    threading.Thread(target=_spin, daemon=True).start()


def run_dashboard() -> None:  # pragma: no cover - requires NiceGUI runtime
    from nicegui import ui

    registry = FleetRegistry()
    _start_ros_bridge(registry)
    port = int(os.environ.get("FLEET_UI_PORT", "8090"))

    @ui.page("/")
    def index() -> None:
        ui.page_title("CyberPhysics Fleet Ground Station")
        with ui.header().classes("items-center justify-between"):
            ui.label("CyberPhysics Fleet Ground Station").classes("text-lg font-bold")
            estop_btn = ui.button(
                "GLOBAL E-STOP",
                color="red",
                on_click=lambda: registry.set_global_estop(not registry.global_estop),
            )

        summary_label = ui.label()
        alerts_col = ui.column().classes("w-full")
        table = ui.table(
            columns=[
                {"name": "vehicle_id", "label": "Vehicle", "field": "vehicle_id"},
                {"name": "kind", "label": "Type", "field": "kind"},
                {"name": "online", "label": "Online", "field": "online"},
                {"name": "mode", "label": "Mode", "field": "mode"},
                {"name": "battery_pct", "label": "Battery %", "field": "battery_pct"},
                {"name": "link_rtt_ms", "label": "RTT ms", "field": "link_rtt_ms"},
                {"name": "estop_engaged", "label": "E-Stop", "field": "estop_engaged"},
            ],
            rows=[],
            row_key="vehicle_id",
        ).classes("w-full")

        def refresh() -> None:
            snap = registry.snapshot(time.monotonic())
            summary_label.set_text(
                f"Online: {snap['online_count']} / {snap['total_count']} | "
                f"Focused: {snap['focused_id']} | "
                f"Global E-Stop: {'ENGAGED' if snap['global_estop'] else 'CLEAR'}"
            )
            estop_btn.props(f"color={'orange' if snap['global_estop'] else 'red'}")
            table.rows = snap["vehicles"]
            table.update()
            alerts_col.clear()
            with alerts_col:
                for alert in snap["alerts"]:
                    ui.label(f"[{alert['severity'].upper()}] {alert['vehicle']}: {alert['message']}")

        ui.timer(0.5, refresh)

    ui.run(host="0.0.0.0", port=port, reload=False, show=False)


if __name__ == "__main__":
    run_dashboard()
