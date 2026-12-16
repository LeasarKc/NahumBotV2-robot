#!/usr/bin/env python3
"""Nodo ROS 2 de GPS para NahumBotV2: publica /gps/fix (NavSatFix) y /gps/vel (TwistStamped)."""

import math

from geometry_msgs.msg import TwistStamped
from nahumbot_localization.gps_driver import GpsReader, compute_position_covariance
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GpsNode(Node):
    def __init__(self) -> None:
        super().__init__("gps_node")

        self.declare_parameter("use_sim", True)
        self.declare_parameter("source", "auto")
        self.declare_parameter("gpsd_host", "127.0.0.1")
        self.declare_parameter("gpsd_port", 2947)
        self.declare_parameter("serial_port", "/dev/serial0")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("rate_hz", 2.0)
        self.declare_parameter("frame_id", "gps_link")

        self.use_sim = bool(self.get_parameter("use_sim").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        rate_hz = max(0.5, float(self.get_parameter("rate_hz").value))

        self.reader = GpsReader(
            use_sim=self.use_sim,
            source=str(self.get_parameter("source").value),
            gpsd_host=str(self.get_parameter("gpsd_host").value),
            gpsd_port=int(self.get_parameter("gpsd_port").value),
            serial_port=str(self.get_parameter("serial_port").value),
            baudrate=int(self.get_parameter("baudrate").value),
            logger=self.get_logger(),
        )

        self._fix_pub = self.create_publisher(NavSatFix, "/gps/fix", qos_profile_sensor_data)
        self._vel_pub = self.create_publisher(TwistStamped, "/gps/vel", qos_profile_sensor_data)
        self._timer = self.create_timer(1.0 / rate_hz, self._poll_gps)

        self.get_logger().info(
            f"gps_node iniciado (use_sim={self.use_sim}, source={self.reader.source}, "
            f"serial={self.reader.serial_port}, rate={rate_hz:.1f} Hz)."
        )

    def _poll_gps(self) -> None:
        data = self.reader.read()
        if data is None:
            return

        stamp = self.get_clock().now().to_msg()

        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = self.frame_id
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude = float(data["lat"])
        fix.longitude = float(data["lng"])
        fix.altitude = float(data["alt"]) if data.get("alt") is not None else 0.0

        cov, cov_type = compute_position_covariance(
            data.get("epx"),
            data.get("epy"),
            data.get("epv"),
            data.get("error_m"),
        )
        fix.position_covariance = [float(x) for x in cov]
        fix.position_covariance_type = cov_type
        self._fix_pub.publish(fix)

        vel = TwistStamped()
        vel.header.stamp = stamp
        vel.header.frame_id = self.frame_id
        speed = float(data.get("speed") or 0.0)
        course_deg = float(data.get("orientation") or 0.0)
        course_rad = math.radians(course_deg)
        # Componentes ENU (East=X, North=Y) + rumbo en radianes en angular.z
        vel.twist.linear.x = speed * math.sin(course_rad)
        vel.twist.linear.y = speed * math.cos(course_rad)
        vel.twist.angular.z = course_rad
        self._vel_pub.publish(vel)

    def close(self) -> None:
        self.reader.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
