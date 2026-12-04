import base64
import os
import threading
import cv2
from constants import is_cam_simulation_mode, is_simulation_mode, simulated_base64_image

width = int(os.getenv("CAMERA_WIDTH", "1920"))
height = int(os.getenv("CAMERA_HEIGHT", "1080"))


def _get_flip_mode() -> str:
    mode = os.getenv("CAMERA_FLIP", "none").strip().lower()
    if mode in ("180", "both", "hv", "vh"):
        return "both"
    if mode in ("v", "vertical"):
        return "v"
    if mode in ("h", "horizontal"):
        return "h"
    return "none"


def _get_jpeg_quality() -> int:
    try:
        q = int(os.getenv("CAMERA_JPEG_QUALITY", "85"))
        return max(10, min(100, q))
    except ValueError:
        return 85


def _apply_cv_flip(frame, flip_mode: str):
    if flip_mode == "v":
        return cv2.flip(frame, 0)
    if flip_mode == "h":
        return cv2.flip(frame, 1)
    if flip_mode == "both":
        return cv2.flip(frame, -1)
    return frame


class _Picamera2Capture:
    """Adaptador de Picamera2 con la misma interfaz (.read/.isOpened/.release) que cv2.VideoCapture."""

    def __init__(self, frame_width=width, frame_height=height, camera_num=0, flip_mode="none"):
        from picamera2 import Picamera2

        self._lock = threading.Lock()
        self._opened = False
        self._flip_mode = flip_mode
        self._hardware_flipped = False
        self._picam2 = Picamera2(camera_num=camera_num)

        config_kwargs = {
            "main": {"size": (frame_width, frame_height), "format": "RGB888"}
        }

        # Aplicar volteo por hardware (ISP) sin consumo extra de CPU
        if flip_mode != "none":
            try:
                from libcamera import Transform

                hflip = flip_mode in ("h", "both")
                vflip = flip_mode in ("v", "both")
                config_kwargs["transform"] = Transform(hflip=hflip, vflip=vflip)
                self._hardware_flipped = True
            except Exception as e:
                print(f"Advertencia: no se pudo usar Transform en Picamera2 ({e}); se volteará con OpenCV.")

        config = self._picam2.create_video_configuration(**config_kwargs)
        self._picam2.configure(config)
        self._picam2.start()
        self._configure_focus()
        self._opened = True

    def _configure_focus(self):
        controls_dict = getattr(self._picam2, "camera_controls", {}) or {}
        if "AfMode" not in controls_dict:
            print(
                "Cámara de enfoque fijo (sin autofocus por software). "
                "Si la imagen se ve borrosa, revisa el plástico protector o gira suavemente el lente."
            )
            return

        lens_pos_env = os.getenv("CAMERA_LENS_POSITION")
        controls_to_set = {}
        if lens_pos_env is not None and lens_pos_env.strip() != "":
            try:
                lens_pos = float(lens_pos_env)
                # AfMode 0 = Manual
                controls_to_set["AfMode"] = 0
                if "LensPosition" in controls_dict:
                    controls_to_set["LensPosition"] = lens_pos
                print(f"Enfoque manual Picamera2 activado (LensPosition={lens_pos}).")
            except ValueError:
                pass

        if not controls_to_set:
            # AfMode 2 = Continuous Autofocus; AfSpeed 1 = Fast
            controls_to_set["AfMode"] = 2
            if "AfSpeed" in controls_dict:
                controls_to_set["AfSpeed"] = 1
            print("Autofocus continuo Picamera2 activado (AfMode=Continuous).")

        try:
            self._picam2.set_controls(controls_to_set)
        except Exception as e:
            print(f"Advertencia: no se pudieron aplicar controles de enfoque ({e}).")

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
                if not self._hardware_flipped and self._flip_mode != "none":
                    frame = _apply_cv_flip(frame, self._flip_mode)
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


class _OpenCVCapture:
    """Wrapper de cv2.VideoCapture que soporta volteo opcional."""

    def __init__(self, cap, flip_mode="none"):
        self._cap = cap
        self._flip_mode = flip_mode

    def isOpened(self):
        return self._cap is not None and self._cap.isOpened()

    def read(self):
        ret, frame = self._cap.read()
        if not ret or frame is None or getattr(frame, "size", 0) == 0:
            return False, None
        if self._flip_mode != "none":
            frame = _apply_cv_flip(frame, self._flip_mode)
        return True, frame

    def release(self):
        if self._cap is not None:
            self._cap.release()


def init_camera():
    """Inicializa la cámara usando Picamera2 (Pi Camera CSI) o OpenCV (USB), según configuración."""
    if is_cam_simulation_mode:
        print("Cámara en modo simulación (imagen estática Base64).")
        return None

    source = os.getenv("CAMERA_SOURCE", "auto").strip().lower()  # auto | picamera2 | opencv
    camera_index = int(os.getenv("CAMERA_INDEX", "0"))
    flip_mode = _get_flip_mode()

    if source in ("auto", "picamera2"):
        try:
            cam = _Picamera2Capture(
                width,
                height,
                camera_num=camera_index,
                flip_mode=flip_mode,
            )
            print(
                f"Cámara inicializada con Picamera2 "
                f"(índice {camera_index}, {width}x{height}, flip={flip_mode})."
            )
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
        print(
            f"Cámara inicializada con OpenCV VideoCapture"
            f"({camera_index}, {width}x{height}, flip={flip_mode})."
        )
        return _OpenCVCapture(cap, flip_mode=flip_mode)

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

    quality = _get_jpeg_quality()
    ok, buffer = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        return None

    return base64.b64encode(buffer).decode("utf-8")
