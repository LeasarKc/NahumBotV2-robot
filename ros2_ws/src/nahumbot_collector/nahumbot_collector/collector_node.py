#!/usr/bin/env python3
"""Nodo ROS 2 del sistema de recolección (compuerta con servos / simulación).

Expone:
  - Action Server: /collector/collect (nahumbot_interfaces/action/CollectTrash)
  - Service:       /collector/set_gate (std_srvs/srv/SetBool: true=abrir, false=cerrar)
  - Publisher:     /collector/status (nahumbot_interfaces/msg/CollectorStatus)
"""

import threading
import time

from nahumbot_interfaces.action import CollectTrash
from nahumbot_interfaces.msg import CollectorStatus
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool


class CollectorNode(Node):
    def __init__(self) -> None:
        super().__init__("collector_node")

        self.declare_parameter("use_sim", True)
        self.declare_parameter("default_open_duration_s", 2.5)
        self.declare_parameter("servo_pin", 12)
        self.declare_parameter("open_pulse_us", 2000)
        self.declare_parameter("close_pulse_us", 1000)

        self.use_sim = bool(self.get_parameter("use_sim").value)
        self.default_open_duration_s = max(0.5, float(self.get_parameter("default_open_duration_s").value))
        self.servo_pin = int(self.get_parameter("servo_pin").value)
        self.open_pulse_us = int(self.get_parameter("open_pulse_us").value)
        self.close_pulse_us = int(self.get_parameter("close_pulse_us").value)

        self._lock = threading.Lock()
        self.state = "CLOSED"
        self.gate_open = False
        self.active = False
        self.capture_confirmed = False
        self.total_collected = 0

        self._cb_group = ReentrantCallbackGroup()
        self._status_pub = self.create_publisher(CollectorStatus, "/collector/status", 10)
        self._gate_srv = self.create_service(
            SetBool, "/collector/set_gate", self._on_set_gate, callback_group=self._cb_group
        )
        self._action_server = ActionServer(
            self,
            CollectTrash,
            "/collector/collect",
            execute_callback=self._execute_collect,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )
        self._status_timer = self.create_timer(0.5, self._publish_status)

        self.get_logger().info(
            f"collector_node listo (use_sim={self.use_sim}, open_duration={self.default_open_duration_s:.1f}s)."
        )

    def _apply_gate_hardware(self, open_gate: bool) -> None:
        # En Fase 3 inicial corre en simulación; cuando se definan servos físicos,
        # aquí se escribirá el pulso PWM (lgpio o PCA9685) usando open_pulse_us/close_pulse_us.
        if not self.use_sim:
            self.get_logger().info(
                f"[HW placeholder] Servo GPIO {self.servo_pin} -> "
                f"{self.open_pulse_us if open_gate else self.close_pulse_us} µs"
            )

    def _publish_status(self) -> None:
        if not rclpy.ok():
            return
        with self._lock:
            msg = CollectorStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.state = self.state
            msg.gate_open = self.gate_open
            msg.active = self.active
            msg.use_sim = self.use_sim
            msg.capture_confirmed = self.capture_confirmed
            msg.total_collected = self.total_collected
        self._status_pub.publish(msg)

    def _on_set_gate(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        with self._lock:
            if self.active:
                response.success = False
                response.message = "Recolección en curso; espera a que finalice o cancélala."
                return response
            self.gate_open = bool(request.data)
            self.state = "OPEN" if self.gate_open else "CLOSED"

        self._apply_gate_hardware(self.gate_open)
        self._publish_status()
        response.success = True
        response.message = f"Compuerta {'abierta' if self.gate_open else 'cerrada'}."
        self.get_logger().info(response.message)
        return response

    def _on_goal(self, _goal_request: CollectTrash.Goal) -> GoalResponse:
        with self._lock:
            if self.active:
                self.get_logger().warning("Goal /collector/collect rechazado: ya hay una recolección activa.")
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        self.get_logger().info("Cancelación solicitada en /collector/collect.")
        return CancelResponse.ACCEPT

    def _execute_collect(self, goal_handle) -> CollectTrash.Result:
        open_duration = float(goal_handle.request.open_duration_s)
        if open_duration <= 0.0:
            open_duration = self.default_open_duration_s

        feedback = CollectTrash.Feedback()
        result = CollectTrash.Result()

        with self._lock:
            self.active = True
            self.state = "OPENING"
            self.capture_confirmed = False
        self._publish_status()

        # 1. Abrir compuerta
        feedback.phase = "OPENING"
        feedback.progress = 0.15
        goal_handle.publish_feedback(feedback)
        self._apply_gate_hardware(True)
        time.sleep(0.4)

        with self._lock:
            self.gate_open = True
            self.state = "COLLECTING"
        self._publish_status()

        # 2. Mantener abierta durante open_duration (interrumpible por cancelación)
        steps = max(1, int(open_duration / 0.1))
        for i in range(steps):
            if goal_handle.is_cancel_requested or not rclpy.ok():
                self._apply_gate_hardware(False)
                with self._lock:
                    self.gate_open = False
                    self.active = False
                    self.state = "CLOSED"
                self._publish_status()
                goal_handle.canceled()
                result.success = False
                result.capture_confirmed = False
                result.message = "Recolección cancelada; compuerta cerrada."
                return result

            feedback.phase = "COLLECTING"
            feedback.progress = 0.2 + 0.65 * ((i + 1) / steps)
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        # 3. Cerrar compuerta
        with self._lock:
            self.state = "CLOSING"
        self._publish_status()
        feedback.phase = "CLOSING"
        feedback.progress = 0.9
        goal_handle.publish_feedback(feedback)
        self._apply_gate_hardware(False)
        time.sleep(0.4)

        with self._lock:
            self.gate_open = False
            self.active = False
            self.state = "CLOSED"
            self.total_collected += 1
            count = self.total_collected
        self._publish_status()

        feedback.phase = "DONE"
        feedback.progress = 1.0
        goal_handle.publish_feedback(feedback)

        goal_handle.succeed()
        result.success = True
        result.capture_confirmed = False  # Conteo lógico (sensor de cesta opcional futuro)
        result.message = f"Recolección completada (total ciclo: {count})."
        self.get_logger().info(result.message)
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CollectorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
