#!/usr/bin/env python3
"""Nodo ROS 2 de detección de basura/botellas (backends: 'hsv' y 'yolo' Ultralytics/ONNX).

Suscribe a /camera/image_raw/compressed (compatible local en Pi 5 o remoto en Jetson Orin Nano)
y publica:
  - /vision/detections (nahumbot_interfaces/TrashDetectionArray)
  - /vision/debug_image (sensor_msgs/CompressedImage con bounding boxes y etiquetas)
"""

import math
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np
from nahumbot_interfaces.msg import TrashDetection, TrashDetectionArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import SetBool


def estimate_geometry(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    img_w: int,
    img_h: int,
    hfov_deg: float = 66.0,
    ref_width_m: float = 0.08,
) -> Tuple[float, float, float, float, float, float]:
    """Calcula (cx_norm, cy_norm, w_norm, h_norm, distance_m, bearing_rad) de un bbox."""
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    bw = max(1.0, x2 - x1)
    bh = max(1.0, y2 - y1)

    cx_norm = ((cx / img_w) - 0.5) * 2.0
    cy_norm = ((cy / img_h) - 0.5) * 2.0
    w_norm = bw / img_w
    h_norm = bh / img_h

    hfov_rad = math.radians(max(10.0, hfov_deg))
    # +bearing = objeto a la izquierda (babor, REP-103)
    bearing_rad = -cx_norm * (hfov_rad * 0.5)

    focal_px = (img_w * 0.5) / math.tan(hfov_rad * 0.5)
    distance_m = (ref_width_m * focal_px) / bw if bw > 2.0 else -1.0
    return cx_norm, cy_norm, w_norm, h_norm, distance_m, bearing_rad


class _HsvDetector:
    """Detector ligero por color verde HSV (útil para validar pipeline y cámara simulada)."""

    def __init__(self, min_radius_px: int = 12):
        self.lower = np.array([35, 80, 70], dtype=np.uint8)
        self.upper = np.array([90, 255, 255], dtype=np.uint8)
        self.min_radius_px = min_radius_px

    def detect(self, frame: np.ndarray) -> List[Tuple[str, float, int, int, int, int]]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        results = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < math.pi * (self.min_radius_px ** 2):
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            conf = min(0.99, 0.65 + (area / (frame.shape[0] * frame.shape[1])) * 4.0)
            results.append(("green_target", float(conf), x, y, x + w, y + h))
        results.sort(key=lambda item: (item[4] - item[2]) * (item[5] - item[3]), reverse=True)
        return results[:5]


class _YoloDetector:
    """Detector basado en Ultralytics YOLO (.pt / .onnx / TensorRT .engine)."""

    def __init__(
        self,
        model_path: str,
        conf_threshold: float = 0.35,
        imgsz: int = 640,
        target_classes: Optional[List[str]] = None,
        logger=None,
    ):
        from ultralytics import YOLO  # Import diferido

        self._model = YOLO(model_path)
        self._conf = float(conf_threshold)
        self._imgsz = int(imgsz)
        self._target_classes = {c.strip().lower() for c in (target_classes or []) if c.strip()}
        if logger:
            logger.info(
                f"Modelo YOLO cargado: '{model_path}' (conf>={self._conf:.2f}, "
                f"imgsz={self._imgsz}, filtro={sorted(self._target_classes) or 'TODAS'})."
            )

    def detect(self, frame: np.ndarray) -> List[Tuple[str, float, int, int, int, int]]:
        preds = self._model.predict(
            frame, conf=self._conf, imgsz=self._imgsz, verbose=False
        )
        results = []
        if not preds:
            return results
        pred = preds[0]
        names = pred.names or {}
        if pred.boxes is None:
            return results

        for box in pred.boxes:
            cls_id = int(box.cls[0].item())
            label = str(names.get(cls_id, cls_id))
            if self._target_classes and label.lower() not in self._target_classes:
                continue
            conf = float(box.conf[0].item())
            x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
            results.append((label, conf, x1, y1, x2, y2))

        results.sort(key=lambda item: item[1], reverse=True)
        return results[:15]


class TrashDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("trash_detector_node")

        self.declare_parameter("backend", "hsv")  # hsv | yolo
        self.declare_parameter("model_path", "yolo11n.pt")
        self.declare_parameter("conf_threshold", 0.35)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("target_classes", "")  # ej: "bottle" o "" para todas
        self.declare_parameter("image_topic", "/camera/image_raw/compressed")
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("debug_jpeg_quality", 75)
        self.declare_parameter("enabled", True)
        self.declare_parameter("hfov_deg", 66.0)
        self.declare_parameter("ref_object_width_m", 0.08)

        self.backend = str(self.get_parameter("backend").value).strip().lower()
        self.model_path = str(self.get_parameter("model_path").value).strip()
        self.conf_threshold = float(self.get_parameter("conf_threshold").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        raw_classes = str(self.get_parameter("target_classes").value)
        self.target_classes = [c.strip() for c in raw_classes.split(",") if c.strip()]
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)
        self.debug_jpeg_quality = max(20, min(95, int(self.get_parameter("debug_jpeg_quality").value)))
        self.enabled = bool(self.get_parameter("enabled").value)
        self.hfov_deg = float(self.get_parameter("hfov_deg").value)
        self.ref_width_m = float(self.get_parameter("ref_object_width_m").value)

        self._detector = self._init_detector()

        self._det_pub = self.create_publisher(TrashDetectionArray, "/vision/detections", 10)
        self._debug_pub = self.create_publisher(
            CompressedImage, "/vision/debug_image", qos_profile_sensor_data
        )
        self._img_sub = self.create_subscription(
            CompressedImage, self.image_topic, self._on_compressed_image, qos_profile_sensor_data
        )
        self._toggle_srv = self.create_service(
            SetBool, "/vision/set_detector_enabled", self._on_toggle_service
        )

        self.get_logger().info(
            f"trash_detector_node listo (backend={self.backend}, enabled={self.enabled}, "
            f"sub={self.image_topic})."
        )

    def _init_detector(self):
        if self.backend == "yolo":
            try:
                return _YoloDetector(
                    model_path=self.model_path,
                    conf_threshold=self.conf_threshold,
                    imgsz=self.imgsz,
                    target_classes=self.target_classes,
                    logger=self.get_logger(),
                )
            except ImportError:
                self.get_logger().error(
                    "No está instalado 'ultralytics' en este entorno. "
                    "Instálalo con: pip3 install --break-system-packages ultralytics "
                    "(o ejecuta este nodo en la Jetson Orin Nano). Usando fallback 'hsv'."
                )
                self.backend = "hsv"
            except Exception as exc:
                self.get_logger().error(
                    f"Error cargando modelo YOLO '{self.model_path}': {exc}. Usando fallback 'hsv'."
                )
                self.backend = "hsv"

        return _HsvDetector()

    def _on_toggle_service(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self.enabled = bool(request.data)
        response.success = True
        response.message = f"Detector {'habilitado' if self.enabled else 'pausado'} ({self.backend})."
        self.get_logger().info(response.message)
        return response

    def _on_compressed_image(self, msg: CompressedImage) -> None:
        if not self.enabled or not msg.data:
            return

        arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None or frame.size == 0:
            return

        h, w = frame.shape[:2]
        t0 = time.monotonic()
        raw_dets = self._detector.detect(frame)
        infer_ms = (time.monotonic() - t0) * 1000.0

        out_msg = TrashDetectionArray()
        out_msg.header = msg.header
        out_msg.backend = self.backend
        out_msg.inference_ms = float(round(infer_ms, 2))

        for label, conf, x1, y1, x2, y2 in raw_dets:
            cx_n, cy_n, w_n, h_n, dist_m, bearing_rad = estimate_geometry(
                x1, y1, x2, y2, w, h, self.hfov_deg, self.ref_width_m
            )
            det = TrashDetection()
            det.label = label
            det.confidence = float(conf)
            det.cx_norm = float(cx_n)
            det.cy_norm = float(cy_n)
            det.width_norm = float(w_n)
            det.height_norm = float(h_n)
            det.distance_m = float(round(dist_m, 2))
            det.bearing_rad = float(round(bearing_rad, 4))
            out_msg.detections.append(det)

            if self.publish_debug_image:
                color = (0, 230, 118) if "bottle" in label.lower() or label == "green_target" else (56, 189, 248)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                tag = f"{label} {int(conf * 100)}%"
                if dist_m > 0:
                    tag += f" {dist_m:.1f}m"
                (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
                ty = max(th + 8, y1 - 6)
                cv2.rectangle(frame, (x1, ty - th - 6), (x1 + tw + 8, ty + 2), color, -1)
                cv2.putText(
                    frame,
                    tag,
                    (x1 + 4, ty - 2),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (15, 23, 42),
                    2,
                    cv2.LINE_AA,
                )

        self._det_pub.publish(out_msg)

        if self.publish_debug_image:
            # HUD superior con backend, latencia y conteo
            hud = f"IA [{self.backend.upper()}] | {infer_ms:.1f} ms | dets: {len(raw_dets)}"
            cv2.rectangle(frame, (8, h - 34), (min(w - 8, 360), h - 8), (15, 23, 42), -1)
            cv2.putText(
                frame,
                hud,
                (14, h - 15),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (56, 189, 248),
                1,
                cv2.LINE_AA,
            )
            ok, buf = cv2.imencode(
                ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_jpeg_quality]
            )
            if ok:
                dbg = CompressedImage()
                dbg.header = msg.header
                dbg.format = "jpeg"
                dbg.data = buf.tobytes()
                self._debug_pub.publish(dbg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrashDetectorNode()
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
