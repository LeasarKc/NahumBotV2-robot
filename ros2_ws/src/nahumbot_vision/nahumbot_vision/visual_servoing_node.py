#!/usr/bin/env python3
"""Nodo de control visual (visual servoing): /vision/detections -> /cmd_vel_vision."""

import time
from typing import Optional

from geometry_msgs.msg import Twist
from nahumbot_interfaces.msg import TrashDetection, TrashDetectionArray
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import SetBool


def compute_visual_twist(
    det: TrashDetection,
    kp_angular: float = 0.8,
    max_angular: float = 0.6,
    forward_speed: float = 0.35,
    stop_distance_m: float = 0.45,
    center_deadband: float = 0.08,
) -> tuple:
    """Calcula (linear_x, angular_z) proporcional para centrar y acercarse a la botella."""
    cx = float(det.cx_norm)
    dist = float(det.distance_m)

    if abs(cx) <= center_deadband:
        angular_z = 0.0
    else:
        # +cx = derecha -> giro horario (angular_z negativo en REP-103)
        angular_z = max(-max_angular, min(max_angular, -kp_angular * cx))

    if dist > 0.0 and dist <= stop_distance_m:
        linear_x = 0.0
    elif abs(cx) > 0.55:
        # Si está muy descentrado, priorizar girar antes de avanzar
        linear_x = 0.0
    else:
        linear_x = float(forward_speed)

    return linear_x, angular_z


class VisualServoingNode(Node):
    def __init__(self) -> None:
        super().__init__("visual_servoing_node")

        self.declare_parameter("enabled", False)
        self.declare_parameter("kp_angular", 0.8)
        self.declare_parameter("max_angular", 0.6)
        self.declare_parameter("forward_speed", 0.35)
        self.declare_parameter("stop_distance_m", 0.45)
        self.declare_parameter("center_deadband", 0.08)
        self.declare_parameter("target_timeout_s", 0.7)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.kp_angular = float(self.get_parameter("kp_angular").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.forward_speed = float(self.get_parameter("forward_speed").value)
        self.stop_distance_m = float(self.get_parameter("stop_distance_m").value)
        self.center_deadband = float(self.get_parameter("center_deadband").value)
        self.target_timeout_s = float(self.get_parameter("target_timeout_s").value)

        self._latest_target: Optional[TrashDetection] = None
        self._latest_target_mono: float = 0.0

        cmd_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_vision", cmd_qos)
        self._det_sub = self.create_subscription(
            TrashDetectionArray, "/vision/detections", self._on_detections, 10
        )
        self._toggle_srv = self.create_service(
            SetBool, "/vision/set_servoing_enabled", self._on_toggle
        )
        self._timer = self.create_timer(0.1, self._control_tick)

        self.get_logger().info(
            f"visual_servoing_node listo (enabled={self.enabled}, stop_dist={self.stop_distance_m:.2f}m)."
        )

    def _on_toggle(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self.enabled = bool(request.data)
        if not self.enabled:
            self._cmd_pub.publish(Twist())
        response.success = True
        response.message = f"Control visual {'activado' if self.enabled else 'desactivado'}."
        self.get_logger().info(response.message)
        return response

    def _on_detections(self, msg: TrashDetectionArray) -> None:
        if not msg.detections:
            return
        # Elegir la detección con mayor confianza
        best = max(msg.detections, key=lambda d: d.confidence)
        self._latest_target = best
        self._latest_target_mono = time.monotonic()

    def _control_tick(self) -> None:
        if not self.enabled:
            return

        if self._latest_target is None or (time.monotonic() - self._latest_target_mono) > self.target_timeout_s:
            self._cmd_pub.publish(Twist())
            return

        lin_x, ang_z = compute_visual_twist(
            self._latest_target,
            kp_angular=self.kp_angular,
            max_angular=self.max_angular,
            forward_speed=self.forward_speed,
            stop_distance_m=self.stop_distance_m,
            center_deadband=self.center_deadband,
        )
        twist = Twist()
        twist.linear.x = lin_x
        twist.angular.z = ang_z
        self._cmd_pub.publish(twist)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisualServoingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node._cmd_pub.publish(Twist())
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
