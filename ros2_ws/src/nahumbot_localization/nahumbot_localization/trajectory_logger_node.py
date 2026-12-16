#!/usr/bin/env python3
"""Nodo ROS 2 para registrar trayectoria GPS en CSV (compatible con trayectoria.csv)."""

import csv
from datetime import datetime
import math
import os
import time
from typing import Optional, Tuple

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import SetBool

CSV_HEADERS = [
    "timestamp",
    "lat",
    "lng",
    "alt_m",
    "error_m",
    "speed_ms",
    "orientation_deg",
    "delta_m",
    "total_m",
    "outlier",
]

OUTLIER_MAX_SPEED_MS = 15.0
OUTLIER_MAX_ERROR_M = 25.0


def haversine_meters(lat1: float, lng1: float, lat2: float, lng2: float) -> float:
    r = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lng2 - lng1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    return r * 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


class TrajectoryLoggerNode(Node):
    def __init__(self) -> None:
        super().__init__("trajectory_logger_node")

        self.declare_parameter("enabled", False)
        self.declare_parameter("file_path", "/workspace/trayectoria.csv")
        self.declare_parameter("interval_s", 1.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.file_path = str(self.get_parameter("file_path").value)
        interval_s = max(0.2, float(self.get_parameter("interval_s").value))

        self._latest_fix: Optional[NavSatFix] = None
        self._latest_speed_ms: float = 0.0
        self._latest_orientation_deg: float = 0.0
        self._last_coords: Optional[Tuple[float, float]] = None
        self._last_time: Optional[float] = None
        self._total_m: float = 0.0

        self._fix_sub = self.create_subscription(
            NavSatFix, "/gps/fix", self._on_fix, qos_profile_sensor_data
        )
        self._vel_sub = self.create_subscription(
            TwistStamped, "/gps/vel", self._on_vel, qos_profile_sensor_data
        )
        self._toggle_srv = self.create_service(
            SetBool, "/trajectory_logger/toggle", self._on_toggle
        )
        self._timer = self.create_timer(interval_s, self._log_tick)

        self.get_logger().info(
            f"trajectory_logger_node listo (enabled={self.enabled}, file={self.file_path})."
        )

    def _on_fix(self, msg: NavSatFix) -> None:
        self._latest_fix = msg

    def _on_vel(self, msg: TwistStamped) -> None:
        self._latest_speed_ms = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self._latest_orientation_deg = (math.degrees(msg.twist.angular.z) + 360.0) % 360.0

    def _on_toggle(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self.enabled = bool(request.data)
        response.success = True
        response.message = (
            f"Registro de trayectoria activado ({self.file_path})."
            if self.enabled
            else "Registro de trayectoria pausado."
        )
        self.get_logger().info(response.message)
        return response

    def _ensure_header(self) -> None:
        parent = os.path.dirname(os.path.abspath(self.file_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        if not os.path.exists(self.file_path) or os.path.getsize(self.file_path) == 0:
            with open(self.file_path, "w", encoding="utf-8", newline="") as f:
                csv.writer(f).writerow(CSV_HEADERS)

    def _log_tick(self) -> None:
        if not self.enabled or self._latest_fix is None:
            return

        fix = self._latest_fix
        lat, lng, alt = float(fix.latitude), float(fix.longitude), float(fix.altitude)
        var_x = float(fix.position_covariance[0])
        var_y = float(fix.position_covariance[4])
        error_m = round(math.sqrt(max(0.0, var_x + var_y)), 2) if (var_x > 0 or var_y > 0) else 0.0

        now = time.monotonic()
        delta_m = 0.0
        outlier = False
        if self._last_coords is not None and self._last_time is not None:
            delta_m = haversine_meters(self._last_coords[0], self._last_coords[1], lat, lng)
            dt = max(0.1, now - self._last_time)
            if (delta_m / dt) > OUTLIER_MAX_SPEED_MS or (error_m > OUTLIER_MAX_ERROR_M):
                outlier = True
            else:
                self._total_m += delta_m

        self._last_coords = (lat, lng)
        self._last_time = now

        try:
            self._ensure_header()
            row = [
                datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                f"{lat:.6f}",
                f"{lng:.6f}",
                f"{alt:.2f}",
                f"{error_m:.2f}",
                f"{self._latest_speed_ms:.2f}",
                f"{self._latest_orientation_deg:.2f}",
                f"{delta_m:.2f}",
                f"{self._total_m:.2f}",
                "true" if outlier else "false",
            ]
            with open(self.file_path, "a", encoding="utf-8", newline="") as f:
                csv.writer(f).writerow(row)
        except Exception as exc:
            self.get_logger().warning(f"No se pudo escribir en {self.file_path}: {exc}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
