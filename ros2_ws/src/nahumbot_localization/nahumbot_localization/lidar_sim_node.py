#!/usr/bin/env python3
"""Nodo simulador de LiDAR 2D (/scan) para probar visualización y evasión sin hardware."""

import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class LidarSimNode(Node):
    def __init__(self) -> None:
        super().__init__("lidar_sim_node")

        self.declare_parameter("frame_id", "lidar_link")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("num_samples", 360)
        self.declare_parameter("range_min", 0.15)
        self.declare_parameter("range_max", 12.0)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.num_samples = max(36, int(self.get_parameter("num_samples").value))
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)

        self._pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self._t0 = time.monotonic()
        self._timer = self.create_timer(1.0 / self.rate_hz, self._publish_scan)

        self.get_logger().info(
            f"lidar_sim_node iniciado ({self.num_samples} pts @ {self.rate_hz:.1f} Hz, "
            f"rango {self.range_min:.2f}-{self.range_max:.1f}m)."
        )

    def _publish_scan(self) -> None:
        t = time.monotonic() - self._t0
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = (2.0 * math.pi) / self.num_samples
        msg.time_increment = (1.0 / self.rate_hz) / self.num_samples
        msg.scan_time = 1.0 / self.rate_hz
        msg.range_min = self.range_min
        msg.range_max = self.range_max

        # Escena simulada: orilla/muelle a ~6m a estribor, boya fija a proa-babor y objeto móvil
        moving_angle = (t * 0.45) % (2.0 * math.pi) - math.pi
        moving_dist = 2.2 + 0.8 * math.sin(t * 0.7)

        ranges = []
        for i in range(self.num_samples):
            angle = msg.angle_min + i * msg.angle_increment
            r = float("inf")

            # Muelle / pared recta a y = -4.5m (estribor)
            sin_a = math.sin(angle)
            if sin_a < -0.15:
                wall_r = -4.5 / sin_a
                if self.range_min <= wall_r <= self.range_max:
                    r = min(r, wall_r + random.uniform(-0.03, 0.03))

            # Boya fija cerca de proa-babor (ángulo ~0.45 rad, distancia ~3.2m)
            if abs(((angle - 0.45 + math.pi) % (2.0 * math.pi)) - math.pi) < 0.09:
                r = min(r, 3.2 + random.uniform(-0.02, 0.02))

            # Obstáculo cercano móvil para probar alerta de proximidad
            if abs(((angle - moving_angle + math.pi) % (2.0 * math.pi)) - math.pi) < 0.07:
                r = min(r, moving_dist + random.uniform(-0.02, 0.02))

            ranges.append(float(r))

        msg.ranges = ranges
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarSimNode()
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
