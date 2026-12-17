#!/usr/bin/env python3
"""Puente FastAPI <-> ROS 2 para mantener compatibilidad con la interfaz web actual."""

import asyncio
import base64
import math
import os
import threading
import time
from typing import Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response
from geojson import Point
from geometry_msgs.msg import Twist, TwistStamped
from nahumbot_interfaces.action import CollectTrash
from nahumbot_interfaces.msg import CollectorStatus, PropulsionStatus, TrashDetectionArray
from pydantic import BaseModel
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CompressedImage, Imu, LaserScan, NavSatFix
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


class ToggleCommand(BaseModel):
    enabled: bool


class GateCommand(BaseModel):
    open: bool


class CollectCommand(BaseModel):
    open_duration_s: float = 2.5
    mode: str = "default"


def _quaternion_to_yaw_deg(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return (math.degrees(math.atan2(siny_cosp, cosy_cosp)) + 360.0) % 360.0


class WebBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("web_bridge_node")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8050)
        self.declare_parameter("cmd_vel_rate_hz", 10.0)
        self.declare_parameter("default_speed", 30)
        self.declare_parameter("pivot_turn", False)
        self.declare_parameter("trajectory_file", "/workspace/trayectoria.csv")

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        cmd_rate_hz = max(2.0, float(self.get_parameter("cmd_vel_rate_hz").value))
        self.pivot_turn = bool(self.get_parameter("pivot_turn").value)
        self.trajectory_file = str(self.get_parameter("trajectory_file").value)

        self._lock = threading.Lock()
        self.movement_mode = "control"
        self.movement_speed = max(0, min(100, int(self.get_parameter("default_speed").value)))
        self.current_action = "stop"
        self.running = False
        self.is_shutting_down = False

        self._propulsion_status = {
            "pulse_left_us": 1500,
            "pulse_right_us": 1500,
            "armed": False,
            "estop": False,
            "use_sim": True,
            "watchdog_triggered": False,
            "backend": "unknown",
        }

        # Caché de sensores para WebSockets
        self._latest_jpeg_b64: Optional[str] = None
        self._latest_frame_seq: int = 0
        self._latest_debug_jpeg_b64: Optional[str] = None
        self._latest_debug_seq: int = 0
        self._latest_debug_monotonic: float = 0.0
        self.vision_overlay_enabled: bool = True
        self._latest_vision_status: dict = {
            "backend": "none",
            "inference_ms": 0.0,
            "detections": [],
        }
        self._collector_status: dict = {
            "state": "CLOSED",
            "gate_open": False,
            "active": False,
            "use_sim": True,
            "capture_confirmed": False,
            "total_collected": 0,
        }
        self._latest_gps: Optional[dict] = None
        self._latest_speed_ms: float = 0.0
        self._latest_gps_course_deg: float = 0.0
        self._latest_imu_yaw_deg: Optional[float] = None
        self._latest_imu_monotonic: float = 0.0
        self._latest_lidar_scan: Optional[dict] = None
        self._latest_lidar_seq: int = 0
        self._latest_lidar_monotonic: float = 0.0

        cmd_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_manual", cmd_qos)
        self._status_sub = self.create_subscription(
            PropulsionStatus, "/propulsion/status", self._on_propulsion_status, 10
        )
        self._cam_sub = self.create_subscription(
            CompressedImage, "/camera/image_raw/compressed", self._on_camera_compressed, qos_profile_sensor_data
        )
        self._gps_fix_sub = self.create_subscription(
            NavSatFix, "/gps/fix", self._on_gps_fix, qos_profile_sensor_data
        )
        self._gps_vel_sub = self.create_subscription(
            TwistStamped, "/gps/vel", self._on_gps_vel, qos_profile_sensor_data
        )
        self._imu_sub = self.create_subscription(
            Imu, "/imu/data", self._on_imu_data, qos_profile_sensor_data
        )
        self._scan_sub = self.create_subscription(
            LaserScan, "/scan", self._on_lidar_scan, qos_profile_sensor_data
        )
        self._debug_cam_sub = self.create_subscription(
            CompressedImage, "/vision/debug_image", self._on_vision_debug_image, qos_profile_sensor_data
        )
        self._det_sub = self.create_subscription(
            TrashDetectionArray, "/vision/detections", self._on_vision_detections, 10
        )
        self._collector_sub = self.create_subscription(
            CollectorStatus, "/collector/status", self._on_collector_status, 10
        )

        self._arm_client = self.create_client(SetBool, "/propulsion/arm")
        self._estop_client = self.create_client(Trigger, "/propulsion/estop")
        self._gate_client = self.create_client(SetBool, "/collector/set_gate")
        self._servoing_client = self.create_client(SetBool, "/vision/set_servoing_enabled")
        self._collect_action_client = ActionClient(self, CollectTrash, "/collector/collect")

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

    def _on_camera_compressed(self, msg: CompressedImage) -> None:
        if not msg.data:
            return
        b64 = base64.b64encode(bytes(msg.data)).decode("ascii")
        with self._lock:
            self._latest_jpeg_b64 = b64
            self._latest_frame_seq += 1

    def _on_vision_debug_image(self, msg: CompressedImage) -> None:
        if not msg.data:
            return
        b64 = base64.b64encode(bytes(msg.data)).decode("ascii")
        with self._lock:
            self._latest_debug_jpeg_b64 = b64
            self._latest_debug_seq += 1
            self._latest_debug_monotonic = time.monotonic()

    def _on_vision_detections(self, msg: TrashDetectionArray) -> None:
        dets = [
            {
                "label": d.label,
                "confidence": round(float(d.confidence), 3),
                "cx_norm": round(float(d.cx_norm), 3),
                "cy_norm": round(float(d.cy_norm), 3),
                "distance_m": round(float(d.distance_m), 2),
                "bearing_rad": round(float(d.bearing_rad), 3),
            }
            for d in msg.detections[:10]
        ]
        with self._lock:
            self._latest_vision_status = {
                "backend": str(msg.backend),
                "inference_ms": round(float(msg.inference_ms), 1),
                "detections": dets,
            }

    def _on_collector_status(self, msg: CollectorStatus) -> None:
        with self._lock:
            self._collector_status = {
                "state": str(msg.state),
                "gate_open": bool(msg.gate_open),
                "active": bool(msg.active),
                "use_sim": bool(msg.use_sim),
                "capture_confirmed": bool(msg.capture_confirmed),
                "total_collected": int(msg.total_collected),
            }

    def _on_gps_fix(self, msg: NavSatFix) -> None:
        var_x = float(msg.position_covariance[0])
        var_y = float(msg.position_covariance[4])
        error_m = round(math.sqrt(max(0.0, var_x + var_y)), 2) if (var_x > 0 or var_y > 0) else None
        with self._lock:
            self._latest_gps = {
                "lat": float(msg.latitude),
                "lng": float(msg.longitude),
                "alt": float(msg.altitude),
                "error_m": error_m,
                "fix_mode": "FIX" if msg.status.status >= 0 else "NO_FIX",
            }

    def _on_gps_vel(self, msg: TwistStamped) -> None:
        speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        course_deg = (math.degrees(msg.twist.angular.z) + 360.0) % 360.0
        with self._lock:
            self._latest_speed_ms = round(speed, 2)
            self._latest_gps_course_deg = round(course_deg, 2)

    def _on_imu_data(self, msg: Imu) -> None:
        yaw_deg = _quaternion_to_yaw_deg(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        with self._lock:
            self._latest_imu_yaw_deg = round(yaw_deg, 2)
            self._latest_imu_monotonic = time.monotonic()

    def _on_lidar_scan(self, msg: LaserScan) -> None:
        total = len(msg.ranges)
        if total == 0:
            return

        # Submuestrear si el LiDAR supera 720 puntos por barrido para mantener WebSocket ágil
        step = max(1, total // 360) if total > 720 else 1
        r_min = float(msg.range_min) if math.isfinite(msg.range_min) else 0.05
        r_max = float(msg.range_max) if math.isfinite(msg.range_max) else 30.0

        points = []
        min_dist: Optional[float] = None
        for i in range(0, total, step):
            r = float(msg.ranges[i])
            if not math.isfinite(r) or r < r_min or r > r_max:
                continue
            angle = float(msg.angle_min) + i * float(msg.angle_increment)
            # REP-103: +X proa (adelante), +Y babor (izquierda)
            x = round(r * math.cos(angle), 3)
            y = round(r * math.sin(angle), 3)
            points.append([x, y])
            if min_dist is None or r < min_dist:
                min_dist = r

        payload = {
            "frame_id": msg.header.frame_id or "lidar_link",
            "range_min": round(r_min, 3),
            "range_max": round(r_max, 3),
            "points": points,
            "min_distance_m": round(min_dist, 3) if min_dist is not None else None,
            "valid_count": len(points),
            "total_count": total,
        }
        with self._lock:
            self._latest_lidar_scan = payload
            self._latest_lidar_seq += 1
            self._latest_lidar_monotonic = time.monotonic()

    def get_latest_lidar_scan(self) -> tuple:
        with self._lock:
            return self._latest_lidar_seq, self._latest_lidar_scan

    def get_latest_frame(self) -> tuple:
        with self._lock:
            if (
                self.vision_overlay_enabled
                and self._latest_debug_jpeg_b64 is not None
                and (time.monotonic() - self._latest_debug_monotonic) < 2.5
            ):
                return f"dbg:{self._latest_debug_seq}", self._latest_debug_jpeg_b64
            return f"raw:{self._latest_frame_seq}", self._latest_jpeg_b64

    def get_latest_location_payload(self) -> Optional[dict]:
        with self._lock:
            if self._latest_gps is None:
                return None
            gps = dict(self._latest_gps)
            speed = self._latest_speed_ms
            # Preferir orientación real de IMU si llegó en los últimos 2 segundos
            if self._latest_imu_yaw_deg is not None and (time.monotonic() - self._latest_imu_monotonic) < 2.0:
                orientation = self._latest_imu_yaw_deg
                orientation_source = "imu"
            else:
                orientation = self._latest_gps_course_deg
                orientation_source = "gps"

        return {
            "coordinates": Point((gps["lng"], gps["lat"])),
            "orientation": orientation,
            "orientation_source": orientation_source,
            "speed": speed,
            "error_m": gps["error_m"],
            "fix_mode": gps["fix_mode"],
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
                twist.linear.x = 0.5 * scale
                twist.angular.z = 0.5 * scale
        elif action == "turn_right":
            if self.pivot_turn:
                twist.angular.z = -scale
            else:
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

        if rclpy.ok():
            try:
                self._cmd_pub.publish(twist)
            except Exception:
                pass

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

    def set_vision_overlay(self, enabled: bool) -> bool:
        with self._lock:
            self.vision_overlay_enabled = bool(enabled)
            return self.vision_overlay_enabled

    def call_visual_servoing(self, enabled: bool) -> dict:
        if not self._servoing_client.wait_for_service(timeout_sec=1.0):
            return {"status": "error", "message": "Servicio /vision/set_servoing_enabled no disponible"}
        req = SetBool.Request()
        req.data = bool(enabled)
        future = self._servoing_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=2.0):
            return {"status": "error", "message": "Timeout llamando a /vision/set_servoing_enabled"}
        res = future.result()
        return {"status": "success" if res.success else "error", "message": res.message}

    def call_collector_gate(self, open_gate: bool) -> dict:
        if not self._gate_client.wait_for_service(timeout_sec=1.0):
            return {"status": "error", "message": "Servicio /collector/set_gate no disponible"}
        req = SetBool.Request()
        req.data = bool(open_gate)
        future = self._gate_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=2.0):
            return {"status": "error", "message": "Timeout llamando a /collector/set_gate"}
        res = future.result()
        return {"status": "success" if res.success else "error", "message": res.message}

    def trigger_collect_action(self, open_duration_s: float = 2.5, mode: str = "default") -> dict:
        if not self._collect_action_client.wait_for_server(timeout_sec=1.0):
            return {"status": "error", "message": "Action server /collector/collect no disponible"}
        goal = CollectTrash.Goal()
        goal.open_duration_s = float(open_duration_s)
        goal.mode = str(mode)
        send_future = self._collect_action_client.send_goal_async(goal)
        done = threading.Event()
        send_future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=2.0):
            return {"status": "error", "message": "Timeout enviando goal /collector/collect"}
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            return {"status": "error", "message": "Goal /collector/collect rechazado (ya hay una recolección activa)"}
        return {"status": "success", "message": "Secuencia de recolección iniciada."}

    def get_current_status(self) -> dict:
        with self._lock:
            return {
                "movement_mode": self.movement_mode,
                "running": self.running,
                "current_action": self.current_action,
                "movement_speed": self.movement_speed,
                "propulsion": dict(self._propulsion_status),
                "vision": {
                    "overlay_enabled": self.vision_overlay_enabled,
                    "has_debug_image": self._latest_debug_jpeg_b64 is not None
                    and (time.monotonic() - self._latest_debug_monotonic) < 2.5,
                    **self._latest_vision_status,
                },
                "collector": dict(self._collector_status),
                "has_camera": self._latest_jpeg_b64 is not None,
                "has_gps": self._latest_gps is not None,
                "has_imu": self._latest_imu_yaw_deg is not None,
                "has_lidar": self._latest_lidar_scan is not None
                and (time.monotonic() - self._latest_lidar_monotonic) < 3.0,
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
                "message": "Los modos autónomos se activan en Fase 4; actualmente solo 'control' está activo.",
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

    @app.put("/vision/overlay")
    def vision_overlay(command: ToggleCommand):
        enabled = node.set_vision_overlay(command.enabled)
        return {
            "status": "success",
            "overlay_enabled": enabled,
            "current_status": node.get_current_status(),
        }

    @app.put("/vision/servoing")
    def vision_servoing(command: ToggleCommand):
        result = node.call_visual_servoing(command.enabled)
        result["current_status"] = node.get_current_status()
        return result

    @app.post("/collector/gate")
    def collector_gate(command: GateCommand):
        result = node.call_collector_gate(command.open)
        result["current_status"] = node.get_current_status()
        return result

    @app.post("/collector/collect")
    def collector_collect(command: CollectCommand):
        result = node.trigger_collect_action(command.open_duration_s, command.mode)
        result["current_status"] = node.get_current_status()
        return result

    @app.websocket("/socket-status")
    async def socket_status(websocket: WebSocket):
        await websocket.accept()
        last_sent = None
        try:
            while not node.is_shutting_down:
                status = node.get_current_status()
                if status != last_sent:
                    await websocket.send_json(status)
                    last_sent = status
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass

    @app.websocket("/socket-camera")
    async def socket_camera(websocket: WebSocket):
        await websocket.accept()
        last_seq = -1
        try:
            while not node.is_shutting_down:
                seq, b64 = node.get_latest_frame()
                if b64 is not None and seq != last_seq:
                    last_seq = seq
                    await websocket.send_text(b64)
                    await asyncio.sleep(0.05)  # ~20 FPS máx
                else:
                    await asyncio.sleep(0.05)
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass

    @app.websocket("/current-location")
    async def current_location(websocket: WebSocket):
        await websocket.accept()
        try:
            while not node.is_shutting_down:
                payload = node.get_latest_location_payload()
                if payload is not None:
                    await websocket.send_json(payload)
                await asyncio.sleep(0.5)
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass

    @app.websocket("/socket-lidar")
    async def socket_lidar(websocket: WebSocket):
        await websocket.accept()
        last_seq = -1
        try:
            while not node.is_shutting_down:
                seq, scan = node.get_latest_lidar_scan()
                if scan is not None and seq != last_seq:
                    last_seq = seq
                    await websocket.send_json(scan)
                await asyncio.sleep(0.1)  # ~10 Hz máx
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass

    @app.get("/trajectory-log")
    def get_trajectory_log():
        path = node.trajectory_file
        if not os.path.exists(path):
            return {"status": "success", "exists": False, "filename": os.path.basename(path), "csv": ""}
        with open(path, "r", encoding="utf-8") as f:
            raw_csv = f.read()
        return {"status": "success", "exists": True, "filename": os.path.basename(path), "csv": raw_csv}

    @app.get("/trajectory-log/download")
    def download_trajectory_log():
        path = node.trajectory_file
        if not os.path.exists(path):
            raise HTTPException(status_code=404, detail=f"Archivo no encontrado ({path})")
        with open(path, "r", encoding="utf-8") as f:
            raw_csv = f.read()
        filename = os.path.basename(path)
        return Response(
            content=raw_csv,
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="{filename}"'},
        )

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
        node.is_shutting_down = True
        node.set_manual_action("stop")
        server.should_exit = True
        web_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
