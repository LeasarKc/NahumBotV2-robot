"""Driver GPS sin estado global (gpsd TCP JSON, NMEA serial directo y simulación)."""

import json
import math
import random
import re
import socket
import threading
import time
from typing import Dict, Optional, Tuple


def _is_valid_coords(lat, lng) -> bool:
    if lat is None or lng is None:
        return False
    try:
        lat_f = float(lat)
        lng_f = float(lng)
    except (TypeError, ValueError):
        return False
    if not (math.isfinite(lat_f) and math.isfinite(lng_f)):
        return False
    if lat_f == 0.0 and lng_f == 0.0:
        return False
    return -90.0 <= lat_f <= 90.0 and -180.0 <= lng_f <= 180.0


def _to_finite_float(value) -> Optional[float]:
    if value is None or value == "":
        return None
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _compute_error_margin(epx: Optional[float], epy: Optional[float], eph: Optional[float]) -> Optional[float]:
    if eph is not None and eph >= 0:
        return round(eph, 2)
    if epx is not None and epy is not None and epx >= 0 and epy >= 0:
        return round(math.hypot(epx, epy), 2)
    if epx is not None and epx >= 0:
        return round(epx, 2)
    if epy is not None and epy >= 0:
        return round(epy, 2)
    return None


def compute_position_covariance(
    epx: Optional[float],
    epy: Optional[float],
    epv: Optional[float],
    error_m: Optional[float],
) -> Tuple[list, int]:
    """Retorna (matriz 3x3 aplanada de 9 floats, covariance_type)."""
    # NavSatFix covariance types: 0=UNKNOWN, 1=APPROXIMATED, 2=DIAGONAL_KNOWN
    if epx is not None and epy is not None and epx > 0 and epy > 0:
        var_x = epx * epx
        var_y = epy * epy
        var_z = (epv * epv) if (epv is not None and epv > 0) else (var_x + var_y)
        return [var_x, 0.0, 0.0, 0.0, var_y, 0.0, 0.0, 0.0, var_z], 2
    if error_m is not None and error_m > 0:
        var = error_m * error_m
        return [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var * 2.0], 1
    return [0.0] * 9, 0


def _extract_lat_lng_regex(line: str) -> Tuple[Optional[float], Optional[float]]:
    match = re.search(r"(\d{4}\.\d+),([NS]),(\d{5}\.\d+),([EW])", line)
    if match:
        lat = int(match.group(1)[:2]) + float(match.group(1)[2:]) / 60.0
        if match.group(2) == "S":
            lat *= -1
        lng = int(match.group(3)[:3]) + float(match.group(3)[3:]) / 60.0
        if match.group(4) == "W":
            lng *= -1
        if _is_valid_coords(lat, lng):
            return lat, lng
    return None, None


class GpsReader:
    """Lector GPS thread-safe con soporte para simulación, gpsd y serial NMEA."""

    def __init__(
        self,
        use_sim: bool = True,
        source: str = "auto",
        gpsd_host: str = "127.0.0.1",
        gpsd_port: int = 2947,
        serial_port: str = "/dev/serial0",
        baudrate: int = 9600,
        logger=None,
    ):
        self.use_sim = bool(use_sim)
        self.source = (source or "auto").strip().lower()
        self.gpsd_host = gpsd_host
        self.gpsd_port = int(gpsd_port)
        self.serial_port = serial_port
        self.baudrate = int(baudrate)
        self._logger = logger

        self._lock = threading.Lock()
        self._gpsd_sock: Optional[socket.socket] = None
        self._gpsd_buffer = ""
        self._serial_conn = None
        self._has_valid_fix = False
        self._last_warn_time = 0.0
        self._last_warn_msg = ""

        self.last_location: Dict[str, object] = {
            "lat": 8.297190,
            "lng": -62.711750,
            "alt": 62.0,
            "speed": 0.0,
            "orientation": 0.0,
            "error_m": None,
            "epx": None,
            "epy": None,
            "epv": None,
            "hdop": None,
            "sats_used": None,
            "fix_mode": "NO_FIX",
        }

    def _warn_throttled(self, msg: str, interval_s: float = 15.0) -> None:
        now = time.monotonic()
        if msg != self._last_warn_msg or (now - self._last_warn_time) >= interval_s:
            if self._logger is not None:
                self._logger.warning(msg)
            self._last_warn_msg = msg
            self._last_warn_time = now

    def _read_simulated(self) -> Dict[str, object]:
        self.last_location["lat"] = float(self.last_location["lat"]) + (random.random() - 0.5) * 0.00005
        self.last_location["lng"] = float(self.last_location["lng"]) + (random.random() - 0.5) * 0.00005
        self.last_location["alt"] = round(random.uniform(60.0, 64.0), 2)
        self.last_location["orientation"] = (
            float(self.last_location["orientation"]) + (random.random() - 0.5) * 4.0 + 360.0
        ) % 360.0
        self.last_location["speed"] = max(0.0, round(random.uniform(0.2, 1.2), 2))
        epx = round(random.uniform(1.2, 2.5), 2)
        epy = round(random.uniform(1.2, 2.5), 2)
        self.last_location["epx"] = epx
        self.last_location["epy"] = epy
        self.last_location["epv"] = round(random.uniform(2.0, 4.0), 2)
        self.last_location["error_m"] = _compute_error_margin(epx, epy, None)
        self.last_location["hdop"] = round(random.uniform(0.8, 1.3), 2)
        self.last_location["sats_used"] = random.randint(8, 12)
        self.last_location["fix_mode"] = "SIM"
        return dict(self.last_location)

    def _close_gpsd(self) -> None:
        if self._gpsd_sock is not None:
            try:
                self._gpsd_sock.close()
            except Exception:
                pass
            self._gpsd_sock = None
            self._gpsd_buffer = ""

    def _close_serial(self) -> None:
        if self._serial_conn is not None:
            try:
                if self._serial_conn.is_open:
                    self._serial_conn.close()
            except Exception:
                pass
            self._serial_conn = None

    def _process_gpsd_line(self, line: str) -> str:
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            return "ignore"

        msg_class = data.get("class")
        if msg_class == "SKY":
            hdop = _to_finite_float(data.get("hdop"))
            if hdop is not None:
                self.last_location["hdop"] = round(hdop, 2)
            sats = data.get("satellites")
            if isinstance(sats, list):
                self.last_location["sats_used"] = sum(
                    1 for s in sats if isinstance(s, dict) and s.get("used")
                )
            return "sky"

        if msg_class != "TPV":
            return "ignore"

        mode = int(data.get("mode", 0) or 0)
        lat = data.get("lat")
        lon = data.get("lon")
        if mode < 2 or not _is_valid_coords(lat, lon):
            self._has_valid_fix = False
            self.last_location["fix_mode"] = "NO_FIX"
            return "no_fix"

        epx = _to_finite_float(data.get("epx"))
        epy = _to_finite_float(data.get("epy"))
        eph = _to_finite_float(data.get("eph"))
        epv = _to_finite_float(data.get("epv"))
        alt = _to_finite_float(
            data.get("altMSL")
            if data.get("altMSL") is not None
            else (data.get("alt") if data.get("alt") is not None else data.get("altHAE"))
        )

        self.last_location["lat"] = float(lat)
        self.last_location["lng"] = float(lon)
        self.last_location["alt"] = round(alt, 2) if alt is not None else 0.0
        self.last_location["epx"] = round(epx, 2) if epx is not None else None
        self.last_location["epy"] = round(epy, 2) if epy is not None else None
        self.last_location["epv"] = round(epv, 2) if epv is not None else None
        self.last_location["error_m"] = _compute_error_margin(epx, epy, eph)
        self.last_location["fix_mode"] = "3D" if mode >= 3 else "2D"

        speed = _to_finite_float(data.get("speed"))
        if speed is not None:
            self.last_location["speed"] = max(0.0, speed)
        track = _to_finite_float(data.get("track"))
        if track is not None:
            self.last_location["orientation"] = track % 360.0

        self._has_valid_fix = True
        return "fix"

    def _read_gpsd(self) -> Optional[Dict[str, object]]:
        if self._gpsd_sock is None:
            sock = socket.create_connection((self.gpsd_host, self.gpsd_port), timeout=0.6)
            sock.sendall(b'?WATCH={"enable":true,"json":true}\n')
            sock.settimeout(0.15)
            self._gpsd_sock = sock
            self._gpsd_buffer = ""

        got_fix = False
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            try:
                chunk = self._gpsd_sock.recv(4096)
                if not chunk:
                    self._close_gpsd()
                    break
                self._gpsd_buffer += chunk.decode("utf-8", errors="replace")
                if len(self._gpsd_buffer) > 65536:
                    self._gpsd_buffer = self._gpsd_buffer[-16384:]
                while "\n" in self._gpsd_buffer:
                    line, self._gpsd_buffer = self._gpsd_buffer.split("\n", 1)
                    if line.strip() and self._process_gpsd_line(line.strip()) == "fix":
                        got_fix = True
                if got_fix:
                    break
            except socket.timeout:
                break

        if got_fix or self._has_valid_fix:
            return dict(self.last_location)
        return None

    def _read_serial(self) -> Optional[Dict[str, object]]:
        import pynmea2
        import serial

        try:
            if self._serial_conn is None or not self._serial_conn.is_open:
                self._serial_conn = serial.Serial(self.serial_port, self.baudrate, timeout=0.25)

            if self._serial_conn.in_waiting > 4096:
                self._serial_conn.reset_input_buffer()

            got_fix = False
            deadline = time.monotonic() + 0.35
            lines_read = 0
            while lines_read < 20 and time.monotonic() < deadline:
                raw = self._serial_conn.readline()
                if not raw:
                    break
                lines_read += 1
                line = raw.decode("ascii", errors="replace").strip()
                if not line:
                    continue

                lat = lng = None
                try:
                    msg = pynmea2.parse(line)
                    stype = getattr(msg, "sentence_type", "")
                    if stype == "GGA" and str(getattr(msg, "gps_qual", "0")) == "0":
                        continue
                    if stype == "RMC" and getattr(msg, "status", "V") != "A":
                        continue
                    if hasattr(msg, "latitude") and hasattr(msg, "longitude"):
                        if _is_valid_coords(msg.latitude, msg.longitude):
                            lat, lng = float(msg.latitude), float(msg.longitude)
                    spd = _to_finite_float(getattr(msg, "spd_over_grnd", None))
                    if spd is not None:
                        # NMEA RMC speed está en nudos -> m/s
                        self.last_location["speed"] = max(0.0, spd * 0.514444)
                    course = _to_finite_float(getattr(msg, "true_course", None))
                    if course is not None:
                        self.last_location["orientation"] = course % 360.0
                    hdop = _to_finite_float(getattr(msg, "horizontal_dil", None))
                    if hdop is not None:
                        self.last_location["hdop"] = round(hdop, 2)
                        self.last_location["error_m"] = round(hdop * 2.5, 2)
                    alt = _to_finite_float(getattr(msg, "altitude", None))
                    if alt is not None:
                        self.last_location["alt"] = round(alt, 2)
                except Exception:
                    lat, lng = _extract_lat_lng_regex(line)

                if _is_valid_coords(lat, lng):
                    self.last_location["lat"] = lat
                    self.last_location["lng"] = lng
                    self.last_location["fix_mode"] = "SERIAL"
                    self._has_valid_fix = True
                    got_fix = True
                    if self._serial_conn.in_waiting == 0:
                        break

            if got_fix or self._has_valid_fix:
                return dict(self.last_location)
            return None
        except Exception as exc:
            self._warn_throttled(f"GPS serial ({self.serial_port}) no disponible: {exc}")
            self._close_serial()
            return None

    def read(self) -> Optional[Dict[str, object]]:
        with self._lock:
            if self.use_sim:
                return self._read_simulated()

            if self.source in ("auto", "gpsd"):
                try:
                    return self._read_gpsd()
                except OSError as exc:
                    self._close_gpsd()
                    if self.source == "gpsd":
                        self._warn_throttled(f"No se pudo conectar a gpsd: {exc}")
                        return None
                    self._warn_throttled(
                        f"gpsd inactivo ({exc}); intentando serial {self.serial_port}..."
                    )
                    return self._read_serial()

            return self._read_serial()

    def close(self) -> None:
        with self._lock:
            self._close_gpsd()
            self._close_serial()
