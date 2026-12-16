#!/usr/bin/env python3
"""Nodo ROS 2 de propulsión para NahumBotV2: /cmd_vel -> ESCs bidireccionales con watchdog."""

import time

from geometry_msgs.msg import Twist
from nahumbot_interfaces.msg import PropulsionStatus
from nahumbot_propulsion.brushless_driver import (
    BrushlessController,
    ESC_PIN_LEFT,
    ESC_PIN_RIGHT,
    NEUTRAL_PULSE_US,
    twist_to_pulses,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import SetBool, Trigger


class PropulsionNode(Node):
    def __init__(self) -> None:
        super().__init__("propulsion_node")

        # Parámetros configurables desde YAML / launch
        self.declare_parameter("use_sim", True)
        self.declare_parameter("auto_arm", True)
        self.declare_parameter("max_speed_pct", 100.0)
        self.declare_parameter("watchdog_timeout_s", 0.75)
        self.declare_parameter("arming_seconds", 2.0)
        self.declare_parameter("reverse_neutral_pause_s", 0.08)
        self.declare_parameter("invert_left", False)
        self.declare_parameter("invert_right", False)
        self.declare_parameter("pin_left", ESC_PIN_LEFT)
        self.declare_parameter("pin_right", ESC_PIN_RIGHT)
        self.declare_parameter("status_rate_hz", 5.0)

        self.use_sim = bool(self.get_parameter("use_sim").value)
        self.auto_arm = bool(self.get_parameter("auto_arm").value)
        self.max_speed_pct = float(self.get_parameter("max_speed_pct").value)
        self.watchdog_timeout_s = max(0.1, float(self.get_parameter("watchdog_timeout_s").value))
        self.arming_seconds = float(self.get_parameter("arming_seconds").value)
        self.reverse_neutral_pause_s = float(self.get_parameter("reverse_neutral_pause_s").value)
        self.invert_left = bool(self.get_parameter("invert_left").value)
        self.invert_right = bool(self.get_parameter("invert_right").value)
        self.pin_left = int(self.get_parameter("pin_left").value)
        self.pin_right = int(self.get_parameter("pin_right").value)
        status_rate_hz = max(1.0, float(self.get_parameter("status_rate_hz").value))

        self.driver = BrushlessController(
            use_sim=self.use_sim,
            pin_left=self.pin_left,
            pin_right=self.pin_right,
            arming_seconds=self.arming_seconds,
            reverse_neutral_pause_s=self.reverse_neutral_pause_s,
            logger=self.get_logger(),
        )

        self.armed = False
        self.estop = False
        self.watchdog_triggered = False
        self._last_cmd_monotonic = 0.0

        if self.auto_arm:
            self.driver.arm()
            self.armed = True

        # QoS profundidad 1 para /cmd_vel (siempre usar el comando más reciente)
        cmd_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._cmd_sub = self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, cmd_qos)
        self._status_pub = self.create_publisher(PropulsionStatus, "/propulsion/status", 10)

        self._arm_srv = self.create_service(SetBool, "/propulsion/arm", self._on_arm_service)
        self._estop_srv = self.create_service(Trigger, "/propulsion/estop", self._on_estop_service)

        self._watchdog_timer = self.create_timer(0.1, self._check_watchdog)
        self._status_timer = self.create_timer(1.0 / status_rate_hz, self._publish_status)

        self.get_logger().info(
            f"propulsion_node listo (backend={self.driver.backend}, use_sim={self.use_sim}, "
            f"armed={self.armed}, watchdog={self.watchdog_timeout_s:.2f}s)."
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_monotonic = time.monotonic()

        if self.estop or not self.armed:
            self.driver.stop()
            return

        prev_left = self.driver.current_pulse_left
        prev_right = self.driver.current_pulse_right
        prev_wd = self.watchdog_triggered

        if self.watchdog_triggered:
            self.watchdog_triggered = False
            self.get_logger().info("Watchdog recuperado: recibiendo /cmd_vel nuevamente.")

        max_speed_pct = float(self.get_parameter("max_speed_pct").value)
        invert_left = bool(self.get_parameter("invert_left").value)
        invert_right = bool(self.get_parameter("invert_right").value)

        p_left, p_right = twist_to_pulses(
            linear_x=msg.linear.x,
            angular_z=msg.angular.z,
            max_speed_pct=max_speed_pct,
            invert_left=invert_left,
            invert_right=invert_right,
        )
        self.driver.set_pulse_us(p_left, p_right)

        if (
            self.driver.current_pulse_left != prev_left
            or self.driver.current_pulse_right != prev_right
            or self.watchdog_triggered != prev_wd
        ):
            self._publish_status()

    def _check_watchdog(self) -> None:
        if not self.armed or self.estop:
            return
        if self._last_cmd_monotonic == 0.0:
            return

        elapsed = time.monotonic() - self._last_cmd_monotonic
        if elapsed > self.watchdog_timeout_s:
            moving = (
                self.driver.current_pulse_left != NEUTRAL_PULSE_US
                or self.driver.current_pulse_right != NEUTRAL_PULSE_US
            )
            if moving or not self.watchdog_triggered:
                self.driver.stop()
                if not self.watchdog_triggered:
                    self.watchdog_triggered = True
                    self.get_logger().warning(
                        f"Watchdog activado: {elapsed:.2f}s sin /cmd_vel -> motores en neutro (1500 µs)."
                    )
                self._publish_status()

    def _on_arm_service(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            self.estop = False
            self.watchdog_triggered = False
            self.driver.arm()
            self.armed = True
            response.success = True
            response.message = "ESCs armados y listos."
            self.get_logger().info("Servicio /propulsion/arm -> ARMADO.")
        else:
            self.driver.stop()
            self.armed = False
            response.success = True
            response.message = "ESCs desarmados y en neutro."
            self.get_logger().info("Servicio /propulsion/arm -> DESARMADO.")
        self._publish_status()
        return response

    def _on_estop_service(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.estop = True
        self.armed = False
        self.driver.stop()
        response.success = True
        response.message = "E-STOP activado: motores detenidos en 1500 µs. Rearma con /propulsion/arm."
        self.get_logger().error("E-STOP ACTIVADO: motores forzados a neutro (1500 µs).")
        self._publish_status()
        return response

    def _publish_status(self) -> None:
        msg = PropulsionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pulse_left_us = int(self.driver.current_pulse_left)
        msg.pulse_right_us = int(self.driver.current_pulse_right)
        msg.armed = bool(self.armed)
        msg.estop = bool(self.estop)
        msg.use_sim = bool(self.use_sim)
        msg.watchdog_triggered = bool(self.watchdog_triggered)
        msg.backend = str(self.driver.backend)
        self._status_pub.publish(msg)

    def shutdown_safe(self) -> None:
        self.get_logger().info("Apagado seguro de propulsion_node: enviando 1500 µs y liberando PWM.")
        self.armed = False
        self.driver.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PropulsionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_safe()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
