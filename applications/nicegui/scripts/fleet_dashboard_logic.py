#!/usr/bin/env python3
"""Pure-Python fleet state aggregator for the CyberPhysics ground station UI.

Tracks multiple vehicles bridged over the shared Wi-Fi HaLow ground station
(``hardware/ground_station.md``): Aerodrone, RACECAR Neo, RACECAR Turret,
Airplane, Boat, Submarine, and Lunar Rover. Kept free of NiceGUI/ROS imports
so discovery, staleness alerts, link monitoring, and global/per-vehicle e-stop
logic are directly unit-testable.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any


@dataclass
class VehicleState:
    vehicle_id: str
    kind: str
    namespace: str
    ui_url: str = ""
    mode: str = "UNKNOWN"
    armed: bool = False
    estop_engaged: bool = False
    battery_pct: float | None = None
    link_rtt_ms: float | None = None
    throttled: bool = False
    cpu_temp_c: float | None = None
    lat: float | None = None
    lon: float | None = None
    alt_m: float = 0.0
    local_x_m: float = 0.0
    local_y_m: float = 0.0
    last_seen_s: float = 0.0
    extra: dict[str, Any] = field(default_factory=dict)


DEFAULT_FLEET_SPECS: tuple[tuple[str, str, str, str], ...] = (
    ("aerodrone", "quadrotor", "/drone0", "http://192.168.2.2:8080"),
    ("racecar_turret", "ugv_turret", "/racecar", "http://192.168.2.10:8080"),
    ("airplane", "fixed_wing", "/plane0", "http://192.168.2.3:8080"),
    ("boat", "usv", "/boat0", "http://192.168.2.4:8080"),
    ("submarine", "rov", "/sub0", "http://192.168.2.2:9092"),
    ("lunar_rover", "rover", "/lunar_rover", ""),
)


class FleetRegistry:
    """Aggregates multi-vehicle telemetry, alerts, focus selection, and e-stop."""

    def __init__(
        self,
        stale_timeout_s: float = 5.0,
        low_battery_pct: float = 20.0,
        high_rtt_ms: float = 150.0,
        preload_defaults: bool = True,
    ):
        self.stale_timeout_s = max(0.5, float(stale_timeout_s))
        self.low_battery_pct = float(low_battery_pct)
        self.high_rtt_ms = float(high_rtt_ms)
        self.vehicles: dict[str, VehicleState] = {}
        self.focused_id: str | None = None
        self.global_estop: bool = False
        if preload_defaults:
            for vid, kind, ns, url in DEFAULT_FLEET_SPECS:
                self.register(vid, kind, ns, url)

    def register(self, vehicle_id: str, kind: str, namespace: str, ui_url: str = "") -> VehicleState:
        state = self.vehicles.get(vehicle_id)
        if state is None:
            state = VehicleState(vehicle_id=vehicle_id, kind=kind, namespace=namespace, ui_url=ui_url)
            self.vehicles[vehicle_id] = state
            if self.focused_id is None:
                self.focused_id = vehicle_id
        else:
            state.kind = kind
            state.namespace = namespace
            if ui_url:
                state.ui_url = ui_url
        if self.global_estop:
            state.estop_engaged = True
        return state

    def update(self, vehicle_id: str, now_s: float, **fields: Any) -> VehicleState:
        if vehicle_id not in self.vehicles:
            kind = str(fields.pop("kind", "generic"))
            ns = str(fields.pop("namespace", f"/{vehicle_id}"))
            self.register(vehicle_id, kind, ns)
        state = self.vehicles[vehicle_id]
        state.last_seen_s = float(now_s)
        for key, value in fields.items():
            if hasattr(state, key):
                setattr(state, key, value)
            else:
                state.extra[key] = value
        if self.global_estop:
            state.estop_engaged = True
        return state

    def set_focus(self, vehicle_id: str) -> None:
        if vehicle_id not in self.vehicles:
            raise KeyError(f"Unknown vehicle: {vehicle_id}")
        self.focused_id = vehicle_id

    def set_vehicle_estop(self, vehicle_id: str, engaged: bool) -> bool:
        if vehicle_id not in self.vehicles:
            raise KeyError(f"Unknown vehicle: {vehicle_id}")
        if self.global_estop and not engaged:
            # Global e-stop cannot be cleared by a single-vehicle release.
            return True
        self.vehicles[vehicle_id].estop_engaged = bool(engaged)
        return self.vehicles[vehicle_id].estop_engaged

    def set_global_estop(self, engaged: bool) -> None:
        self.global_estop = bool(engaged)
        if self.global_estop:
            for state in self.vehicles.values():
                state.estop_engaged = True

    def is_online(self, vehicle_id: str, now_s: float) -> bool:
        state = self.vehicles[vehicle_id]
        return state.last_seen_s > 0.0 and (float(now_s) - state.last_seen_s) <= self.stale_timeout_s

    def alerts(self, now_s: float) -> list[dict[str, str]]:
        items: list[dict[str, str]] = []
        if self.global_estop:
            items.append({"vehicle": "ALL", "severity": "critical", "message": "Global fleet e-stop engaged"})
        for vid, state in sorted(self.vehicles.items()):
            if state.last_seen_s == 0.0:
                continue
            online = self.is_online(vid, now_s)
            if not online:
                items.append({
                    "vehicle": vid,
                    "severity": "error",
                    "message": f"Heartbeat stale ({float(now_s) - state.last_seen_s:.1f}s)",
                })
            if state.estop_engaged and not self.global_estop:
                items.append({"vehicle": vid, "severity": "warning", "message": "E-stop engaged"})
            if state.battery_pct is not None and state.battery_pct <= self.low_battery_pct:
                items.append({
                    "vehicle": vid,
                    "severity": "critical",
                    "message": f"Low battery ({state.battery_pct:.0f}%)",
                })
            if state.throttled:
                items.append({"vehicle": vid, "severity": "warning", "message": "Thermal/power throttling active"})
            if state.link_rtt_ms is not None and state.link_rtt_ms > self.high_rtt_ms:
                items.append({
                    "vehicle": vid,
                    "severity": "warning",
                    "message": f"High HaLow RTT ({state.link_rtt_ms:.0f} ms)",
                })
        return items

    def snapshot(self, now_s: float) -> dict[str, Any]:
        return {
            "global_estop": self.global_estop,
            "focused_id": self.focused_id,
            "online_count": sum(1 for vid in self.vehicles if self.is_online(vid, now_s)),
            "total_count": len(self.vehicles),
            "alerts": self.alerts(now_s),
            "vehicles": [
                {**asdict(state), "online": self.is_online(vid, now_s)}
                for vid, state in sorted(self.vehicles.items())
            ],
        }
