#!/usr/bin/env python3
"""Puente FastAPI <-> ROS 2 para mantener compatibilidad con la interfaz web actual."""

import threading
from typing import Optional

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from geometry_msgs.msg import Twist
from nahumbot_interfaces.msg import PropulsionStatus
from pydantic import BaseModel
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import SetBool, Trigger
import uvicorn

VALID_CONTROL_ACTIONS = {"forward", "backward", "turn_left", "turn_right", "stop"}


class Command(BaseModel):
    action: str
    speed: Optional[int] = None


class CommandSpeed(BaseModel):
    movement_speed: int


class CommandMode(BaseModel):
    movement_mode: str


class ArmCommand(BaseModel):
    arm: bool


class WebBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("web_bridge_node")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8050)
        self.declare_parameter("cmd_vel_rate_hz", 10.0)
        self.declare_parameter("default_speed", 30)
        self.declare_parameter("pivot_turn", False)

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        cmd_rate_hz = max(2.0, float(self.get_parameter("cmd_vel_rate_hz").value))
        self.pivot_turn = bool(self.get_parameter("pivot_turn").value)

        self._lock = threading.Lock()
        self.movement_mode = "control"
        self.movement_speed = max(0, min(100, int(self.get_parameter("default_speed").value)))
        self.current_action = "stop"
        self.running = False

        self._propulsion_status = {
            "pulse_left_us": 1500,
            "pulse_right_us": 1500,
            "armed": False,
            "estop": False,
            "use_sim": True,
            "watchdog_triggered": False,
            "backend": "unknown",
        }

        cmd_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_manual", cmd_qos)
        self._status_sub = self.create_subscription(
            PropulsionStatus, "/propulsion/status", self._on_propulsion_status, 10
        )

        self._arm_client = self.create_client(SetBool, "/propulsion/arm")
        self._estop_client = self.create_client(Trigger, "/propulsion/estop")

        self._cmd_timer = self.create_timer(1.0 / cmd_rate_hz, self._publish_active_cmd)

        self.get_logger().info(
            f"web_bridge_node listo -> http://{self.host}:{self.port} "
            f"(publicando /cmd_vel_manual a {cmd_rate_hz:.0f} Hz)."
        )

    def _on_propulsion_status(self, msg: PropulsionStatus) -> None:
        with self._lock:
            self._propulsion_status = {
                "pulse_left_us": int(msg.pulse_left_us),
                "pulse_right_us": int(msg.pulse_right_us),
                "armed": bool(msg.armed),
                "estop": bool(msg.estop),
                "use_sim": bool(msg.use_sim),
                "watchdog_triggered": bool(msg.watchdog_triggered),
                "backend": str(msg.backend),
            }

    def _action_to_twist(self, action: str, speed_pct: int) -> Twist:
        twist = Twist()
        scale = max(0.0, min(100.0, float(speed_pct))) / 100.0

        if action == "forward":
            twist.linear.x = scale
        elif action == "backward":
            twist.linear.x = -scale
        elif action == "turn_left":
            if self.pivot_turn:
                twist.angular.z = scale
            else:
                # Igual al comportamiento legacy: motor izq neutro, der avanza
                twist.linear.x = 0.5 * scale
                twist.angular.z = 0.5 * scale
        elif action == "turn_right":
            if self.pivot_turn:
                twist.angular.z = -scale
            else:
                # Igual al comportamiento legacy: motor izq avanza, der neutro
                twist.linear.x = 0.5 * scale
                twist.angular.z = -0.5 * scale
        return twist

    def _publish_active_cmd(self) -> None:
        with self._lock:
            if not self.running or self.current_action == "stop":
                return
            action = self.current_action
            speed = self.movement_speed

        self._cmd_pub.publish(self._action_to_twist(action, speed))

    def set_manual_action(self, action: str, speed: Optional[int] = None) -> None:
        action = action.lower().strip()
        with self._lock:
            if speed is not None:
                self.movement_speed = max(0, min(100, int(speed)))

            if action not in VALID_CONTROL_ACTIONS or action == "stop":
                self.current_action = "stop"
                self.running = False
                twist = Twist()
            else:
                self.current_action = action
                self.running = True
                twist = self._action_to_twist(action, self.movement_speed)

        self._cmd_pub.publish(twist)

    def set_speed(self, speed: int) -> int:
        with self._lock:
            self.movement_speed = max(0, min(100, int(speed)))
            active = self.running and self.current_action != "stop"
            action = self.current_action
            new_speed = self.movement_speed

        if active:
            self._cmd_pub.publish(self._action_to_twist(action, new_speed))
        return new_speed

    def trigger_estop(self) -> dict:
        self.set_manual_action("stop")
        if not self._estop_client.wait_for_service(timeout_sec=1.0):
            return {"status": "error", "message": "Servicio /propulsion/estop no disponible"}
        future = self._estop_client.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=2.0):
            return {"status": "error", "message": "Timeout llamando a /propulsion/estop"}
        res = future.result()
        return {"status": "success" if res.success else "error", "message": res.message}

    def call_arm(self, arm: bool) -> dict:
        if not arm:
            self.set_manual_action("stop")
        if not self._arm_client.wait_for_service(timeout_sec=1.0):
            return {"status": "error", "message": "Servicio /propulsion/arm no disponible"}
        req = SetBool.Request()
        req.data = bool(arm)
        future = self._arm_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=4.0):
            return {"status": "error", "message": "Timeout llamando a /propulsion/arm"}
        res = future.result()
        return {"status": "success" if res.success else "error", "message": res.message}

    def get_current_status(self) -> dict:
        with self._lock:
            return {
                "movement_mode": self.movement_mode,
                "running": self.running,
                "current_action": self.current_action,
                "movement_speed": self.movement_speed,
                "propulsion": dict(self._propulsion_status),
            }


def create_app(node: WebBridgeNode) -> FastAPI:
    app = FastAPI(title="NahumBotV2 ROS 2 Web Bridge")
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/")
    def read_root():
        status = node.get_current_status()
        return {
            "bridge": "ros2",
            "ros_node": node.get_name(),
            "simulation_mode": status["propulsion"]["use_sim"],
            "current_status": status,
        }

    @app.get("/current-status")
    def current_status():
        return {"status": "success", "current_status": node.get_current_status()}

    @app.put("/change-speed")
    def change_speed(command: CommandSpeed):
        new_speed = node.set_speed(command.movement_speed)
        return {
            "status": "success",
            "speed": new_speed,
            "current_status": node.get_current_status(),
        }

    @app.put("/change-mode")
    def change_mode(command: CommandMode):
        mode = command.movement_mode.lower().strip()
        if mode != "control":
            return {
                "status": "error",
                "message": "En Fase 1 solo está activo el modo 'control' (los modos autónomos se conectan en Fase 4).",
                "current_status": node.get_current_status(),
            }
        node.set_manual_action("stop")
        return {
            "status": "success",
            "mode": "control",
            "current_status": node.get_current_status(),
        }

    @app.post("/control-robot")
    def control_robot(command: Command):
        action = command.action.lower().strip()
        node.set_manual_action(action, speed=command.speed)
        return {
            "status": "success",
            "action": action if action in VALID_CONTROL_ACTIONS else "stop",
            "current_status": node.get_current_status(),
        }

    @app.post("/estop")
    def estop():
        result = node.trigger_estop()
        result["current_status"] = node.get_current_status()
        return result

    @app.post("/arm")
    def arm(command: ArmCommand):
        result = node.call_arm(command.arm)
        result["current_status"] = node.get_current_status()
        return result

    return app


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebBridgeNode()
    app = create_app(node)

    config = uvicorn.Config(app, host=node.host, port=node.port, log_level="info")
    server = uvicorn.Server(config)
    server.install_signal_handlers = lambda: None

    web_thread = threading.Thread(target=server.run, name="uvicorn-web-bridge", daemon=True)
    web_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.set_manual_action("stop")
        server.should_exit = True
        web_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
