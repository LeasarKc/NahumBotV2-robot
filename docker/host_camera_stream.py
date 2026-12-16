#!/usr/bin/env python3
"""Servidor MJPEG liviano en el host de la Raspberry Pi 5 usando Picamera2 (CSI).

Permite que `camera_node` dentro de Docker (con network_mode: host) reciba frames
de la Pi Camera CSI (ej. ov64a40) aprovechando el ISP hardware y autofocus del host.

Uso en el host de la Raspberry Pi 5:
    python3 docker/host_camera_stream.py --width 640 --height 480 --fps 15
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import threading
import time


class _FrameHub:
    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame: bytes = b""
        self._seq: int = 0

    def update(self, jpeg_bytes: bytes) -> None:
        with self._cond:
            self._frame = jpeg_bytes
            self._seq += 1
            self._cond.notify_all()

    def wait_next(self, last_seq: int, timeout: float = 2.0):
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout=timeout)
            return self._seq, self._frame


def _make_handler(hub: _FrameHub):
    class MjpegHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return  # Silenciar logs por cada request

        def do_GET(self):
            if self.path in ("/", "/health"):
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                self.wfile.write(b"OK - NahumBotV2 Host Camera MJPEG Stream\n")
                return

            if self.path != "/stream.mjpg":
                self.send_error(404)
                return

            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()

            last_seq = -1
            try:
                while True:
                    seq, frame = hub.wait_next(last_seq, timeout=2.0)
                    if not frame or seq == last_seq:
                        continue
                    last_seq = seq
                    self.wfile.write(b"--FRAME\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

    return MjpegHandler


def _normalize_flip(mode: str) -> str:
    m = (mode or "none").strip().lower()
    if m in ("180", "both", "hv", "vh"):
        return "both"
    if m in ("v", "vertical"):
        return "v"
    if m in ("h", "horizontal"):
        return "h"
    return "none"


def main() -> None:
    parser = argparse.ArgumentParser(description="Puente MJPEG Picamera2 (host Pi 5 -> Docker ROS 2)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--camera-index", type=int, default=0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--quality", type=int, default=80)
    parser.add_argument("--flip", default="none", choices=["none", "h", "v", "both", "180"])
    parser.add_argument("--lens-position", type=float, default=-1.0)
    args = parser.parse_args()

    from picamera2 import Picamera2
    from PIL import Image as PilImage

    flip_mode = _normalize_flip(args.flip)
    picam2 = Picamera2(camera_num=args.camera_index)

    # RGB888 en Picamera2 entrega orden BGR en memoria; usar XBGR8888/RGB con PIL o cv2
    config_kwargs = {"main": {"size": (args.width, args.height), "format": "BGR888"}}
    if flip_mode != "none":
        try:
            from libcamera import Transform

            config_kwargs["transform"] = Transform(
                hflip=flip_mode in ("h", "both"),
                vflip=flip_mode in ("v", "both"),
            )
        except Exception as exc:
            print(f"Advertencia: Transform no disponible ({exc}).")

    config = picam2.create_video_configuration(**config_kwargs)
    picam2.configure(config)
    picam2.start()

    # Configurar autofocus si la cámara lo soporta
    controls_dict = getattr(picam2, "camera_controls", {}) or {}
    if "AfMode" in controls_dict:
        ctrl = {}
        if args.lens_position >= 0.0:
            ctrl["AfMode"] = 0
            if "LensPosition" in controls_dict:
                ctrl["LensPosition"] = float(args.lens_position)
        else:
            ctrl["AfMode"] = 2
            if "AfSpeed" in controls_dict:
                ctrl["AfSpeed"] = 1
        try:
            picam2.set_controls(ctrl)
        except Exception:
            pass

    hub = _FrameHub()
    stop_event = threading.Event()
    quality = max(10, min(100, args.quality))
    interval = 1.0 / max(1.0, args.fps)

    def capture_loop() -> None:
        while not stop_event.is_set():
            t0 = time.monotonic()
            try:
                # capture_array con BGR888 entrega RGB para PIL (canal 0=R, 1=G, 2=B en libcamera)
                arr = picam2.capture_array()
                if arr is not None and arr.size > 0:
                    buf = io.BytesIO()
                    PilImage.fromarray(arr).save(buf, format="JPEG", quality=quality)
                    hub.update(buf.getvalue())
            except Exception as exc:
                print(f"Error capturando frame: {exc}")
                time.sleep(0.2)
            elapsed = time.monotonic() - t0
            if elapsed < interval:
                stop_event.wait(interval - elapsed)

    cap_thread = threading.Thread(target=capture_loop, daemon=True)
    cap_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), _make_handler(hub))
    print(
        f"Host Camera MJPEG activo -> http://{args.host}:{args.port}/stream.mjpg "
        f"({args.width}x{args.height} @ {args.fps:.1f} FPS, quality={quality}, flip={flip_mode})"
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        server.shutdown()
        server.server_close()
        picam2.stop()
        picam2.close()
        print("Host Camera MJPEG detenido.")


if __name__ == "__main__":
    main()
