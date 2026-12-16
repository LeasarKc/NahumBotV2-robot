#!/usr/bin/env python3
"""Nodo ROS 2 de cámara para NahumBotV2 (Picamera2 / OpenCV / simulación)."""

import math
import threading
import time
from typing import Optional, Tuple
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def _normalize_flip(mode: str) -> str:
    m = (mode or "none").strip().lower()
    if m in ("180", "both", "hv", "vh"):
        return "both"
    if m in ("v", "vertical"):
        return "v"
    if m in ("h", "horizontal"):
        return "h"
    return "none"


def _apply_cv_flip(frame: np.ndarray, flip_mode: str) -> np.ndarray:
    if flip_mode == "v":
        return cv2.flip(frame, 0)
    if flip_mode == "h":
        return cv2.flip(frame, 1)
    if flip_mode == "both":
        return cv2.flip(frame, -1)
    return frame


class _SimulatedCapture:
    """Genera frames sintéticos con timestamp y un objetivo móvil para pruebas sin cámara."""

    def __init__(self, width: int, height: int):
        self._width = width
        self._height = height
        self._t0 = time.monotonic()
        self._opened = True

    def isOpened(self) -> bool:
        return self._opened

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if not self._opened:
            return False, None
        t = time.monotonic() - self._t0
        frame = np.full((self._height, self._width, 3), (120, 75, 25), dtype=np.uint8)

        # Horizonte simulado
        horizon = int(self._height * 0.35)
        frame[:horizon, :] = (200, 160, 110)

        # Objeto verde móvil simulando una botella flotante
        cx = int(self._width * 0.5 + math.sin(t * 0.9) * (self._width * 0.3))
        cy = int(self._height * 0.65 + math.cos(t * 1.3) * 20)
        cv2.circle(frame, (cx, cy), 28, (60, 220, 60), -1)
        cv2.circle(frame, (cx, cy), 28, (255, 255, 255), 2)

        cv2.putText(
            frame,
            f"NahumBotV2 SIM CAM | t={t:6.1f}s",
            (16, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        return True, frame

    def release(self) -> None:
        self._opened = False


class _Picamera2Capture:
    """Adaptador de Picamera2 (import diferido solo si está disponible en la Pi)."""

    def __init__(
        self,
        width: int,
        height: int,
        camera_num: int = 0,
        flip_mode: str = "none",
        lens_position: float = -1.0,
        logger=None,
    ):
        from picamera2 import Picamera2

        self._lock = threading.Lock()
        self._opened = False
        self._flip_mode = flip_mode
        self._hardware_flipped = False
        self._logger = logger
        self._picam2 = Picamera2(camera_num=camera_num)

        config_kwargs = {"main": {"size": (width, height), "format": "RGB888"}}
        if flip_mode != "none":
            try:
                from libcamera import Transform

                config_kwargs["transform"] = Transform(
                    hflip=flip_mode in ("h", "both"),
                    vflip=flip_mode in ("v", "both"),
                )
                self._hardware_flipped = True
            except Exception as exc:
                if self._logger:
                    self._logger.warning(f"No se pudo aplicar Transform en Picamera2: {exc}")

        config = self._picam2.create_video_configuration(**config_kwargs)
        self._picam2.configure(config)
        self._picam2.start()
        self._configure_focus(lens_position)
        self._opened = True

    def _configure_focus(self, lens_position: float) -> None:
        controls_dict = getattr(self._picam2, "camera_controls", {}) or {}
        if "AfMode" not in controls_dict:
            return
        controls_to_set = {}
        if lens_position >= 0.0:
            controls_to_set["AfMode"] = 0
            if "LensPosition" in controls_dict:
                controls_to_set["LensPosition"] = float(lens_position)
        else:
            controls_to_set["AfMode"] = 2
            if "AfSpeed" in controls_dict:
                controls_to_set["AfSpeed"] = 1
        try:
            self._picam2.set_controls(controls_to_set)
        except Exception:
            pass

    def isOpened(self) -> bool:
        return self._opened

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if not self._opened:
            return False, None
        with self._lock:
            try:
                frame = self._picam2.capture_array()
                if frame is None or frame.size == 0:
                    return False, None
                if not self._hardware_flipped and self._flip_mode != "none":
                    frame = _apply_cv_flip(frame, self._flip_mode)
                return True, frame
            except Exception:
                return False, None

    def release(self) -> None:
        with self._lock:
            if self._opened:
                try:
                    self._picam2.stop()
                    self._picam2.close()
                except Exception:
                    pass
                finally:
                    self._opened = False


class _OpenCVCapture:
    def __init__(self, cap: cv2.VideoCapture, flip_mode: str = "none"):
        self._cap = cap
        self._flip_mode = flip_mode

    def isOpened(self) -> bool:
        return self._cap is not None and self._cap.isOpened()

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        ret, frame = self._cap.read()
        if not ret or frame is None or getattr(frame, "size", 0) == 0:
            return False, None
        if self._flip_mode != "none":
            frame = _apply_cv_flip(frame, self._flip_mode)
        return True, frame

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()


class _MjpegStreamCapture:
    """Lee un stream MJPEG HTTP (ej. host_camera_stream.py en 127.0.0.1:8081/stream.mjpg)."""

    def __init__(self, url: str, flip_mode: str = "none", logger=None):
        self._url = url
        self._flip_mode = flip_mode
        self._logger = logger
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest_jpeg: Optional[bytes] = None
        self._connected = False
        self._thread = threading.Thread(target=self._reader_loop, name="mjpeg-reader", daemon=True)
        self._thread.start()

    def _reader_loop(self) -> None:
        while not self._stop.is_set():
            try:
                with urllib.request.urlopen(self._url, timeout=3.0) as resp:
                    self._connected = True
                    buf = bytearray()
                    while not self._stop.is_set():
                        chunk = resp.read(8192)
                        if not chunk:
                            break
                        buf.extend(chunk)
                        # Buscar delimitadores JPEG SOI (FFD8) ... EOI (FFD9)
                        start = buf.find(b"\xff\xd8")
                        if start == -1:
                            if len(buf) > 131072:
                                buf.clear()
                            continue
                        end = buf.find(b"\xff\xd9", start + 2)
                        if end != -1:
                            jpeg = bytes(buf[start : end + 2])
                            del buf[: end + 2]
                            with self._lock:
                                self._latest_jpeg = jpeg
            except Exception:
                self._connected = False
                self._stop.wait(1.0)

    def isOpened(self) -> bool:
        return not self._stop.is_set()

    def read_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return self._latest_jpeg

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        jpeg = self.read_jpeg()
        if not jpeg:
            return False, None
        arr = np.frombuffer(jpeg, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None or frame.size == 0:
            return False, None
        if self._flip_mode != "none":
            frame = _apply_cv_flip(frame, self._flip_mode)
        return True, frame

    def release(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.5)


def _check_http_reachable(url: str, timeout: float = 1.0) -> bool:
    try:
        health_url = url.rsplit("/", 1)[0] + "/health"
        with urllib.request.urlopen(health_url, timeout=timeout) as resp:
            return resp.status == 200
    except Exception:
        return False


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_node")

        self.declare_parameter("use_sim", True)
        self.declare_parameter("source", "auto")  # auto | mjpeg | picamera2 | opencv
        self.declare_parameter("stream_url", "http://127.0.0.1:8081/stream.mjpg")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("flip_mode", "none")
        self.declare_parameter("jpeg_quality", 80)
        self.declare_parameter("lens_position", -1.0)
        self.declare_parameter("publish_raw", True)
        self.declare_parameter("frame_id", "camera_link")

        self.use_sim = bool(self.get_parameter("use_sim").value)
        self.source = str(self.get_parameter("source").value).strip().lower()
        self.stream_url = str(self.get_parameter("stream_url").value).strip()
        self.camera_index = int(self.get_parameter("camera_index").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = max(1.0, float(self.get_parameter("fps").value))
        self.flip_mode = _normalize_flip(str(self.get_parameter("flip_mode").value))
        self.jpeg_quality = max(10, min(100, int(self.get_parameter("jpeg_quality").value)))
        self.lens_position = float(self.get_parameter("lens_position").value)
        self.publish_raw = bool(self.get_parameter("publish_raw").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self._raw_pub = (
            self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
            if self.publish_raw
            else None
        )
        self._comp_pub = self.create_publisher(
            CompressedImage, "/camera/image_raw/compressed", qos_profile_sensor_data
        )

        self._cap = self._open_camera()
        self._warned_no_frame = False
        self._timer = self.create_timer(1.0 / self.fps, self._capture_and_publish)

    def _open_camera(self):
        if self.use_sim:
            self.get_logger().info(
                f"camera_node en modo simulación ({self.width}x{self.height} @ {self.fps:.1f} FPS)."
            )
            return _SimulatedCapture(self.width, self.height)

        if self.source == "mjpeg" or (self.source == "auto" and _check_http_reachable(self.stream_url)):
            self.get_logger().info(f"Cámara conectada al puente MJPEG del host ({self.stream_url}).")
            return _MjpegStreamCapture(self.stream_url, flip_mode=self.flip_mode, logger=self.get_logger())

        if self.source in ("auto", "picamera2"):
            try:
                cam = _Picamera2Capture(
                    width=self.width,
                    height=self.height,
                    camera_num=self.camera_index,
                    flip_mode=self.flip_mode,
                    lens_position=self.lens_position,
                    logger=self.get_logger(),
                )
                self.get_logger().info(
                    f"Cámara abierta con Picamera2 (idx={self.camera_index}, {self.width}x{self.height})."
                )
                return cam
            except ImportError:
                if self.source == "picamera2":
                    self.get_logger().error("Picamera2 no está instalado en este contenedor.")
                    return None
            except Exception as exc:
                self.get_logger().warning(f"No se pudo abrir Picamera2 ({exc}); probando OpenCV.")
                if self.source == "picamera2":
                    return None

        cap = cv2.VideoCapture(self.camera_index)
        if cap is not None and cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.get_logger().info(
                f"Cámara abierta con OpenCV (idx={self.camera_index}, {self.width}x{self.height})."
            )
            return _OpenCVCapture(cap, flip_mode=self.flip_mode)

        if cap is not None:
            cap.release()
        self.get_logger().warning(
            f"No se pudo abrir ninguna cámara (source={self.source}, index={self.camera_index}). "
            "camera_node quedará inactivo sin detener el sistema."
        )
        return None

    def _capture_and_publish(self) -> None:
        if self._cap is None or not self._cap.isOpened():
            return

        # Atajo sin re-codificar JPEG si venimos de _MjpegStreamCapture y no hay flip por software
        if isinstance(self._cap, _MjpegStreamCapture) and self.flip_mode == "none":
            jpeg = self._cap.read_jpeg()
            if not jpeg:
                return
            self._warned_no_frame = False
            stamp = self.get_clock().now().to_msg()
            comp_msg = CompressedImage()
            comp_msg.header.stamp = stamp
            comp_msg.header.frame_id = self.frame_id
            comp_msg.format = "jpeg"
            comp_msg.data = jpeg
            self._comp_pub.publish(comp_msg)

            if self._raw_pub is not None and self._raw_pub.get_subscription_count() > 0:
                arr = np.frombuffer(jpeg, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is not None and frame.size > 0:
                    raw_msg = Image()
                    raw_msg.header.stamp = stamp
                    raw_msg.header.frame_id = self.frame_id
                    raw_msg.height = int(frame.shape[0])
                    raw_msg.width = int(frame.shape[1])
                    raw_msg.encoding = "bgr8"
                    raw_msg.is_bigendian = 0
                    raw_msg.step = int(frame.shape[1] * frame.shape[2])
                    raw_msg.data = frame.tobytes()
                    self._raw_pub.publish(raw_msg)
            return

        ok, frame = self._cap.read()
        if not ok or frame is None or frame.size == 0:
            if not self._warned_no_frame:
                self.get_logger().warning("La cámara devolvió un frame vacío.")
                self._warned_no_frame = True
            return
        self._warned_no_frame = False

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height))

        stamp = self.get_clock().now().to_msg()

        if self._raw_pub is not None:
            raw_msg = Image()
            raw_msg.header.stamp = stamp
            raw_msg.header.frame_id = self.frame_id
            raw_msg.height = int(frame.shape[0])
            raw_msg.width = int(frame.shape[1])
            raw_msg.encoding = "bgr8"
            raw_msg.is_bigendian = 0
            raw_msg.step = int(frame.shape[1] * frame.shape[2])
            raw_msg.data = frame.tobytes()
            self._raw_pub.publish(raw_msg)

        encoded_ok, buf = cv2.imencode(
            ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        )
        if encoded_ok:
            comp_msg = CompressedImage()
            comp_msg.header.stamp = stamp
            comp_msg.header.frame_id = self.frame_id
            comp_msg.format = "jpeg"
            comp_msg.data = buf.tobytes()
            self._comp_pub.publish(comp_msg)

    def close(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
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
