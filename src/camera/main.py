import base64
import os
import threading
import cv2
from constants import is_cam_simulation_mode, is_simulation_mode, simulated_base64_image

width = int(os.getenv("CAMERA_WIDTH", "1920"))
height = int(os.getenv("CAMERA_HEIGHT", "1080"))


class _Picamera2Capture:
    """Adaptador de Picamera2 con la misma interfaz (.read/.isOpened/.release) que cv2.VideoCapture."""

    def __init__(self, frame_width=width, frame_height=height, camera_num=0):
        from picamera2 import Picamera2

        self._lock = threading.Lock()
        self._opened = False
        self._picam2 = Picamera2(camera_num=camera_num)
        # En Picamera2, RGB888 entrega bytes en orden BGR (compatible directo con OpenCV)
        config = self._picam2.create_video_configuration(
            main={"size": (frame_width, frame_height), "format": "RGB888"}
        )
        self._picam2.configure(config)
        self._picam2.start()
        self._opened = True

    def isOpened(self):
        return self._opened

    def read(self):
        if not self._opened:
            return False, None
        with self._lock:
            try:
                frame = self._picam2.capture_array()
                if frame is None or frame.size == 0:
                    return False, None
                return True, frame
            except Exception as e:
                print(f"Error capturando frame con Picamera2: {e}")
                return False, None

    def release(self):
        with self._lock:
            if self._opened:
                try:
                    self._picam2.stop()
                    self._picam2.close()
                except Exception:
                    pass
                finally:
                    self._opened = False


def init_camera():
    """Inicializa la cámara usando Picamera2 (Pi Camera CSI) o OpenCV (USB), según configuración."""
    if is_cam_simulation_mode:
        print("Cámara en modo simulación (imagen estática Base64).")
        return None

    source = os.getenv("CAMERA_SOURCE", "auto").strip().lower()  # auto | picamera2 | opencv
    camera_index = int(os.getenv("CAMERA_INDEX", "0"))

    if source in ("auto", "picamera2"):
        try:
            cam = _Picamera2Capture(width, height, camera_num=camera_index)
            print(f"Cámara inicializada con Picamera2 (índice {camera_index}, {width}x{height}).")
            return cam
        except ImportError:
            if source == "picamera2":
                print(
                    "Error: Picamera2 no está instalado. Instálalo en Raspberry Pi con: "
                    "sudo apt install -y python3-picamera2"
                )
                return None
        except Exception as e:
            print(f"No se pudo inicializar Picamera2 (índice {camera_index}): {e}")
            if source == "picamera2":
                return None

    cap = cv2.VideoCapture(camera_index)
    if cap is not None and cap.isOpened():
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        print(f"Cámara inicializada con OpenCV VideoCapture({camera_index}, {width}x{height}).")
        return cap

    if cap is not None:
        cap.release()
    print(
        f"Advertencia: no se pudo abrir ninguna cámara (source={source}, index={camera_index}). "
        "Verifica 'rpicam-hello --list-cameras' (CSI) o 'v4l2-ctl --list-devices' (USB)."
    )
    return None


def obj_data(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def get_image(camera):
    if is_cam_simulation_mode:
        return simulated_base64_image

    if camera is None or not camera.isOpened():
        return None

    ret, frame = camera.read()
    if not ret or frame is None or getattr(frame, "size", 0) == 0:
        return None

    if frame.shape[1] != width or frame.shape[0] != height:
        frame = cv2.resize(frame, (width, height))

    ok, buffer = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    if not ok:
        return None

    return base64.b64encode(buffer).decode("utf-8")
