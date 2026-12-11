#!/usr/bin/env python3
"""Air-to-ground target handoff between Aerodrone and RACECAR Turret over Zenoh.

Translates an aerial target track (geolocated by the Aerodrone tracker in ENU
or WGS84 coordinates) into:
1. A safe standoff Nav2 waypoint (``geometry_msgs/PoseStamped``) for the
   ground vehicle, respecting geofence and standoff radius limits.
2. A turret target hint (JSON on ``/team/turret_target_hint``) giving class,
   bearing, elevation, and range in the ground vehicle's map frame.

Safety invariants are enforced deterministically in ``AirGroundHandoffCore``:
- Stale tracks, low-confidence tracks, and out-of-geofence targets are rejected.
- Any target ever flagged as a person (``is_person`` or ``person_seen``) sets
  ``allow_fire_request = False`` unconditionally.
- When e-stop is engaged, no pursuit goals are emitted.
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import asdict, dataclass
from typing import Any

METERS_PER_DEG_LAT = 111_320.0
PERSON_CLASSES = frozenset({"person", "pedestrian", "people"})


@dataclass(frozen=True)
class AerialTargetReport:
    target_id: str
    class_name: str
    confidence: float
    timestamp_s: float
    east_m: float | None = None
    north_m: float | None = None
    up_m: float = 0.0
    latitude: float | None = None
    longitude: float | None = None
    person_seen: bool = False
    source_vehicle: str = "aerodrone"


@dataclass(frozen=True)
class HandoffConfig:
    origin_lat: float = 37.9234
    origin_lon: float = -122.5967
    standoff_distance_m: float = 4.0
    max_pursuit_radius_m: float = 150.0
    min_confidence: float = 0.35
    max_track_age_s: float = 2.0
    turret_mount_height_m: float = 0.35


@dataclass(frozen=True)
class HandoffDecision:
    accepted: bool
    reason: str
    goal_x_m: float | None = None
    goal_y_m: float | None = None
    goal_yaw_rad: float | None = None
    target_x_m: float | None = None
    target_y_m: float | None = None
    bearing_rad: float | None = None
    elevation_rad: float | None = None
    distance_m: float | None = None
    target_id: str = ""
    class_name: str = ""
    allow_fire_request: bool = False
    source_vehicle: str = "aerodrone"

    def to_hint_dict(self) -> dict[str, Any]:
        return asdict(self)


def latlon_to_local_xy(
    lat: float, lon: float, origin_lat: float, origin_lon: float
) -> tuple[float, float]:
    north_m = (float(lat) - float(origin_lat)) * METERS_PER_DEG_LAT
    east_m = (
        (float(lon) - float(origin_lon))
        * METERS_PER_DEG_LAT
        * math.cos(math.radians(float(origin_lat)))
    )
    return east_m, north_m


class AirGroundHandoffCore:
    """Pure-Python air-to-ground target handoff planner and safety gate."""

    def __init__(self, config: HandoffConfig | None = None):
        self.config = config or HandoffConfig()
        self.estop_engaged = False
        self._person_ids: set[str] = set()

    def set_estop(self, engaged: bool) -> None:
        self.estop_engaged = bool(engaged)

    def _resolve_target_xy(self, report: AerialTargetReport) -> tuple[float, float] | None:
        if report.east_m is not None and report.north_m is not None:
            if math.isfinite(report.east_m) and math.isfinite(report.north_m):
                return float(report.east_m), float(report.north_m)
            return None
        if report.latitude is not None and report.longitude is not None:
            if math.isfinite(report.latitude) and math.isfinite(report.longitude):
                return latlon_to_local_xy(
                    report.latitude,
                    report.longitude,
                    self.config.origin_lat,
                    self.config.origin_lon,
                )
        return None

    def evaluate(
        self,
        report: AerialTargetReport,
        ground_pose_xy: tuple[float, float],
        now_s: float,
    ) -> HandoffDecision:
        cls_lower = str(report.class_name or "").strip().lower()
        is_person = (
            report.person_seen
            or not cls_lower
            or cls_lower in PERSON_CLASSES
            or report.target_id in self._person_ids
        )
        if is_person and report.target_id:
            self._person_ids.add(report.target_id)

        if self.estop_engaged:
            return HandoffDecision(False, "e-stop engaged", target_id=report.target_id, class_name=cls_lower)

        age_s = float(now_s) - float(report.timestamp_s)
        if age_s > self.config.max_track_age_s or age_s < -0.5:
            return HandoffDecision(
                False,
                f"track age {age_s:.2f}s outside [0, {self.config.max_track_age_s:.2f}]s",
                target_id=report.target_id,
                class_name=cls_lower,
            )

        if not math.isfinite(report.confidence) or report.confidence < self.config.min_confidence:
            return HandoffDecision(
                False,
                f"confidence {report.confidence:.2f} below {self.config.min_confidence:.2f}",
                target_id=report.target_id,
                class_name=cls_lower,
            )

        target_xy = self._resolve_target_xy(report)
        if target_xy is None:
            return HandoffDecision(False, "missing finite target coordinates", target_id=report.target_id, class_name=cls_lower)

        tx, ty = target_xy
        origin_dist = math.hypot(tx, ty)
        if origin_dist > self.config.max_pursuit_radius_m:
            return HandoffDecision(
                False,
                f"target {origin_dist:.1f}m exceeds geofence radius {self.config.max_pursuit_radius_m:.1f}m",
                target_id=report.target_id,
                class_name=cls_lower,
            )

        gx, gy = float(ground_pose_xy[0]), float(ground_pose_xy[1])
        if not (math.isfinite(gx) and math.isfinite(gy)):
            return HandoffDecision(False, "non-finite ground vehicle pose", target_id=report.target_id, class_name=cls_lower)

        dx, dy = tx - gx, ty - gy
        dist = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx) if dist > 1e-6 else 0.0
        standoff = max(0.5, float(self.config.standoff_distance_m))
        if dist > standoff:
            ratio = (dist - standoff) / dist
            goal_x = gx + dx * ratio
            goal_y = gy + dy * ratio
        else:
            goal_x, goal_y = gx, gy

        dz = float(report.up_m) - self.config.turret_mount_height_m
        elevation = math.atan2(dz, max(dist, 0.1))

        return HandoffDecision(
            accepted=True,
            reason="ok",
            goal_x_m=goal_x,
            goal_y_m=goal_y,
            goal_yaw_rad=bearing,
            target_x_m=tx,
            target_y_m=ty,
            bearing_rad=bearing,
            elevation_rad=elevation,
            distance_m=dist,
            target_id=report.target_id,
            class_name=cls_lower,
            allow_fire_request=not is_person,
            source_vehicle=report.source_vehicle,
        )


def _run_ros_node() -> None:  # pragma: no cover - requires ROS 2 runtime
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Bool, String

    class AirGroundHandoffNode(Node):
        def __init__(self) -> None:
            super().__init__("air_ground_handoff")
            cfg = HandoffConfig(
                origin_lat=float(os.environ.get("INITIAL_LAT", "37.9234")),
                origin_lon=float(os.environ.get("INITIAL_LON", "-122.5967")),
                standoff_distance_m=float(os.environ.get("TEAM_STANDOFF_M", "4.0")),
                max_pursuit_radius_m=float(os.environ.get("TEAM_GEOFENCE_M", "150.0")),
            )
            self.core = AirGroundHandoffCore(cfg)
            self.ground_xy = (0.0, 0.0)
            self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
            self.hint_pub = self.create_publisher(String, "/team/turret_target_hint", 10)
            self.create_subscription(String, "/tracking/target_handoff", self._on_handoff, 10)
            self.create_subscription(Odometry, "/odom", self._on_ground_odom, 10)
            self.create_subscription(Bool, "/team/emergency_stop", self._on_estop, 10)
            self.get_logger().info("Air-ground handoff bridge ready")

        def _on_estop(self, msg: Bool) -> None:
            self.core.set_estop(bool(msg.data))

        def _on_ground_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            self.ground_xy = (float(p.x), float(p.y))

        def _on_handoff(self, msg: String) -> None:
            try:
                raw = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            report = AerialTargetReport(
                target_id=str(raw.get("target_id", "")),
                class_name=str(raw.get("class_name", "")),
                confidence=float(raw.get("confidence", 0.0)),
                timestamp_s=float(raw.get("timestamp_s", time.time())),
                east_m=raw.get("east_m"),
                north_m=raw.get("north_m"),
                up_m=float(raw.get("up_m", 0.0)),
                latitude=raw.get("latitude"),
                longitude=raw.get("longitude"),
                person_seen=bool(raw.get("person_seen", False)),
                source_vehicle=str(raw.get("source_vehicle", "aerodrone")),
            )
            decision = self.core.evaluate(report, self.ground_xy, now_s=time.time())
            hint = String()
            hint.data = json.dumps(decision.to_hint_dict())
            self.hint_pub.publish(hint)
            if decision.accepted and decision.goal_x_m is not None and decision.goal_y_m is not None:
                goal = PoseStamped()
                goal.header.frame_id = "map"
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.pose.position.x = decision.goal_x_m
                goal.pose.position.y = decision.goal_y_m
                yaw = decision.goal_yaw_rad or 0.0
                goal.pose.orientation.z = math.sin(yaw * 0.5)
                goal.pose.orientation.w = math.cos(yaw * 0.5)
                self.goal_pub.publish(goal)

    rclpy.init()
    node = AirGroundHandoffNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    _run_ros_node()
