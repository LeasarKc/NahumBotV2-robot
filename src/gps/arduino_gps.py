import json
import math
import os
import random
import re
import socket
import threading
import time

import pynmea2
import serial

try:
    from constants import disable_gps, is_simulation_mode, simulate_gps
except ImportError:
    disable_gps = False
    is_simulation_mode = False
    simulate_gps = False

DEFAULT_GPS_SOURCE = os.getenv("GPS_SOURCE", "auto").strip().lower()  # auto | gpsd | serial
DEFAULT_GPSD_HOST = os.getenv("GPSD_HOST", "127.0.0.1")
DEFAULT_GPSD_PORT = int(os.getenv("GPSD_PORT", "2947"))
DEFAULT_GPS_PORT = os.getenv("GPS_SERIAL_PORT", "/dev/ttyACM0")
DEFAULT_GPS_BAUDRATE = int(os.getenv("GPS_BAUDRATE", "115200"))

# Variable global para almacenar la última ubicación conocida
last_known_location = {
    "lat": 8.297190438715472,
    "lng": -62.71175014484465,
    "alt": None,
    "speed": 0.0,
    "orientation": 0.0,
    "error_m": None,
    "epx": None,
    "epy": None,
    "eph": None,
    "epv": None,
    "eps": None,
    "epd": None,
    "hdop": None,
    "vdop": None,
    "pdop": None,
    "sats_used": None,
    "sats_visible": None,
    "snr_avg": None,
    "fix_mode": "NO_FIX",
    "fix_monotonic": None,
}

_has_valid_fix = False
_last_read_monotonic = 0.0
_last_read_result = None
_read_cache_lock = threading.Lock()
_CACHE_TTL_SECONDS = 0.45
_serial_conn = None
_serial_config = (None, None)
_serial_lock = threading.Lock()

_gpsd_sock = None
_gpsd_buffer = ""
_gpsd_lock = threading.Lock()
_gpsd_connected_logged = False
_last_error_log_time = 0.0
_last_error_message = ""


def _log_throttled(message: str, interval_seconds: float = 10.0) -> None:
    global _last_error_log_time, _last_error_message
    now = time.monotonic()
    if message != _last_error_message or (now - _last_error_log_time) >= interval_seconds:
        print(message)
        _last_error_message = message
        _last_error_log_time = now


def _is_valid_coords(lat, lng):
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


def extract_lat_lng(line):
    """Extrae manualmente latitud y longitud si la línea es imperfecta."""
    match = re.search(r"(\d{4}\.\d+),([NS]),(\d{5}\.\d+),([EW])", line)
    if match:
        lat_deg = int(match.group(1)[:2])
        lat_min = float(match.group(1)[2:])
        lat = lat_deg + (lat_min / 60.0)
        if match.group(2) == "S":
            lat *= -1

        lng_deg = int(match.group(3)[:3])
        lng_min = float(match.group(3)[3:])
        lng = lng_deg + (lng_min / 60.0)
        if match.group(4) == "W":
            lng *= -1

        if _is_valid_coords(lat, lng):
            return lat, lng
    return None, None


def extract_orientation(line):
    """Extrae la orientación si el Arduino envía líneas tipo 'Ori: 123.45'."""
    match = re.search(r"Ori:\s*(-?\d+(?:\.\d+)?)", line, re.IGNORECASE)
    if match:
        try:
            return float(match.group(1)) % 360.0
        except ValueError:
            return None
    return None


def _to_finite_float(value):
    if value is None or value == "":
        return None
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _compute_error_margin(epx, epy, eph):
    if eph is not None and eph >= 0:
        return round(eph, 2)
    if epx is not None and epy is not None and epx >= 0 and epy >= 0:
        return round(math.hypot(epx, epy), 2)
    if epx is not None and epx >= 0:
        return round(epx, 2)
    if epy is not None and epy >= 0:
        return round(epy, 2)
    return None


def _generate_simulated_gps_update():
    latitude_variance = (random.random() - 0.5) * 0.0002
    longitude_variance = (random.random() - 0.5) * 0.0002
    orientation_variance = (random.random() - 0.5) * 5.0
    speed_variance = (random.random() - 0.5) * 0.2
    epx = round(random.uniform(1.2, 3.0), 2)
    epy = round(random.uniform(1.2, 3.0), 2)
    epv = round(random.uniform(2.0, 4.5), 2)
    hdop = round(random.uniform(0.8, 1.5), 2)

    last_known_location["lat"] += latitude_variance
    last_known_location["lng"] += longitude_variance
    last_known_location["alt"] = round(random.uniform(60.0, 65.0), 2)
    last_known_location["orientation"] = (
        last_known_location["orientation"] + orientation_variance + 360.0
    ) % 360.0
    last_known_location["speed"] = max(0.0, last_known_location["speed"] + speed_variance)
    last_known_location["epx"] = epx
    last_known_location["epy"] = epy
    last_known_location["eph"] = None
    last_known_location["epv"] = epv
    last_known_location["eps"] = round(random.uniform(0.1, 0.5), 2)
    last_known_location["epd"] = round(random.uniform(2.0, 8.0), 2)
    last_known_location["hdop"] = hdop
    last_known_location["vdop"] = round(hdop * 1.2, 2)
    last_known_location["pdop"] = round(hdop * 1.4, 2)
    last_known_location["sats_used"] = random.randint(7, 10)
    last_known_location["sats_visible"] = random.randint(10, 14)
    last_known_location["snr_avg"] = round(random.uniform(32.0, 42.0), 1)
    last_known_location["error_m"] = _compute_error_margin(epx, epy, None)
    last_known_location["fix_mode"] = "SIM"
    last_known_location["fix_monotonic"] = time.monotonic()
    return dict(last_known_location)


def _close_gpsd_unlocked():
    global _gpsd_sock, _gpsd_buffer, _gpsd_connected_logged
    if _gpsd_sock is not None:
        try:
            _gpsd_sock.close()
        except Exception:
            pass
        finally:
            _gpsd_sock = None
            _gpsd_buffer = ""
            _gpsd_connected_logged = False


def close_gpsd_connection():
    """Cierra la conexión TCP con gpsd de forma segura."""
    with _gpsd_lock:
        _close_gpsd_unlocked()


def _process_gpsd_sky(data: dict) -> None:
    hdop = _to_finite_float(data.get("hdop"))
    vdop = _to_finite_float(data.get("vdop"))
    pdop = _to_finite_float(data.get("pdop"))
    if hdop is not None:
        last_known_location["hdop"] = round(hdop, 2)
    if vdop is not None:
        last_known_location["vdop"] = round(vdop, 2)
    if pdop is not None:
        last_known_location["pdop"] = round(pdop, 2)

    satellites = data.get("satellites")
    if isinstance(satellites, list):
        last_known_location["sats_visible"] = len(satellites)
        used_sats = [s for s in satellites if isinstance(s, dict) and s.get("used")]
        last_known_location["sats_used"] = len(used_sats)

        snr_source = used_sats if used_sats else [s for s in satellites if isinstance(s, dict)]
        snr_values = []
        for sat in snr_source:
            ss = _to_finite_float(sat.get("ss"))
            if ss is not None and ss > 0:
                snr_values.append(ss)
        if snr_values:
            last_known_location["snr_avg"] = round(sum(snr_values) / len(snr_values), 1)
        else:
            last_known_location["snr_avg"] = None


def _process_gpsd_line(line: str) -> str:
    """Retorna 'fix', 'no_fix', 'sky' o 'ignore' según el mensaje JSON de gpsd."""
    global _has_valid_fix
    try:
        data = json.loads(line)
    except json.JSONDecodeError:
        return "ignore"

    msg_class = data.get("class")
    if msg_class == "SKY":
        _process_gpsd_sky(data)
        return "sky"

    if msg_class != "TPV":
        return "ignore"

    mode = int(data.get("mode", 0) or 0)
    lat = data.get("lat")
    lon = data.get("lon")
    if mode < 2 or not _is_valid_coords(lat, lon):
        _has_valid_fix = False
        last_known_location["fix_mode"] = "NO_FIX"
        _log_throttled(f"gpsd conectado, esperando fix satelital (mode={mode})...")
        return "no_fix"

    epx = _to_finite_float(data.get("epx"))
    epy = _to_finite_float(data.get("epy"))
    eph = _to_finite_float(data.get("eph"))
    epv = _to_finite_float(data.get("epv"))
    eps = _to_finite_float(data.get("eps"))
    epd = _to_finite_float(data.get("epd"))
    alt = _to_finite_float(
        data.get("altMSL")
        if data.get("altMSL") is not None
        else (data.get("alt") if data.get("alt") is not None else data.get("altHAE"))
    )

    last_known_location["lat"] = float(lat)
    last_known_location["lng"] = float(lon)
    last_known_location["alt"] = round(alt, 2) if alt is not None else None
    last_known_location["epx"] = round(epx, 2) if epx is not None else None
    last_known_location["epy"] = round(epy, 2) if epy is not None else None
    last_known_location["eph"] = round(eph, 2) if eph is not None else None
    last_known_location["epv"] = round(epv, 2) if epv is not None else None
    last_known_location["eps"] = round(eps, 2) if eps is not None else None
    last_known_location["epd"] = round(epd, 2) if epd is not None else None
    last_known_location["error_m"] = _compute_error_margin(epx, epy, eph)
    last_known_location["fix_mode"] = "3D" if mode >= 3 else "2D"
    last_known_location["fix_monotonic"] = time.monotonic()

    speed = _to_finite_float(data.get("speed"))
    if speed is not None:
        last_known_location["speed"] = max(0.0, speed)

    track = _to_finite_float(data.get("track"))
    if track is not None:
        last_known_location["orientation"] = track % 360.0

    _has_valid_fix = True
    return "fix"


def read_gps_from_gpsd(host=None, port=None):
    """Lee coordenadas desde el daemon gpsd (TCP JSON, mismo que usa cgps)."""
    global _gpsd_sock, _gpsd_buffer, _gpsd_connected_logged

    target_host = host or os.getenv("GPSD_HOST", DEFAULT_GPSD_HOST)
    target_port = int(port or os.getenv("GPSD_PORT", str(DEFAULT_GPSD_PORT)))

    with _gpsd_lock:
        try:
            if _gpsd_sock is None:
                sock = socket.create_connection((target_host, target_port), timeout=1.5)
                sock.sendall(b'?WATCH={"enable":true,"json":true}\n')
                sock.settimeout(0.25)
                _gpsd_sock = sock
                _gpsd_buffer = ""
                if not _gpsd_connected_logged:
                    print(f"GPS conectado vía gpsd ({target_host}:{target_port})")
                    _gpsd_connected_logged = True

            got_tpv = False
            lost_fix = False
            deadline = time.monotonic() + 1.1

            while time.monotonic() < deadline:
                try:
                    chunk = _gpsd_sock.recv(4096)
                    if not chunk:
                        _close_gpsd_unlocked()
                        break

                    _gpsd_buffer += chunk.decode("utf-8", errors="replace")
                    if len(_gpsd_buffer) > 65536:
                        _gpsd_buffer = _gpsd_buffer[-16384:]

                    while "\n" in _gpsd_buffer:
                        line, _gpsd_buffer = _gpsd_buffer.split("\n", 1)
                        line = line.strip()
                        if not line:
                            continue
                        status = _process_gpsd_line(line)
                        if status == "fix":
                            got_tpv = True
                            lost_fix = False
                        elif status == "no_fix":
                            lost_fix = True

                    if got_tpv:
                        break
                except socket.timeout:
                    if got_tpv:
                        break
                    continue

            if got_tpv:
                return dict(last_known_location)

            if lost_fix:
                return None

            if _has_valid_fix:
                return dict(last_known_location)

            return None
        except OSError as e:
            _close_gpsd_unlocked()
            raise e


def _get_serial_connection(port, baudrate):
    global _serial_conn, _serial_config

    if (
        _serial_conn is not None
        and _serial_conn.is_open
        and _serial_config == (port, baudrate)
    ):
        return _serial_conn

    _close_serial_unlocked()
    _serial_conn = serial.Serial(port, baudrate, timeout=0.5)
    _serial_config = (port, baudrate)
    return _serial_conn


def _close_serial_unlocked():
    global _serial_conn, _serial_config
    if _serial_conn is not None:
        try:
            if _serial_conn.is_open:
                _serial_conn.close()
        except Exception:
            pass
        finally:
            _serial_conn = None
            _serial_config = (None, None)


def close_gps_serial():
    """Cierra la conexión serial y/o gpsd del GPS de forma segura."""
    with _serial_lock:
        _close_serial_unlocked()
    close_gpsd_connection()


def _parse_nmea_line(line):
    """Retorna (lat, lng, speed, orientation, hdop) extraídos de una línea serial."""
    orientation = extract_orientation(line)
    if orientation is not None:
        return None, None, None, orientation, None

    lat = None
    lng = None
    speed = None
    hdop = None

    try:
        msg = pynmea2.parse(line)
        sentence_type = getattr(msg, "sentence_type", "")

        # Ignorar tramas sin fix válido
        if sentence_type == "GGA" and str(getattr(msg, "gps_qual", "0")) == "0":
            return None, None, None, None, None
        if sentence_type == "RMC" and getattr(msg, "status", "V") != "A":
            return None, None, None, None, None

        if hasattr(msg, "latitude") and hasattr(msg, "longitude"):
            if _is_valid_coords(msg.latitude, msg.longitude):
                lat, lng = float(msg.latitude), float(msg.longitude)

        if lat is None or lng is None:
            lat, lng = extract_lat_lng(line)

        speed = _to_finite_float(getattr(msg, "spd_over_grnd", None))

        raw_course = _to_finite_float(getattr(msg, "true_course", None))
        if raw_course is not None:
            orientation = raw_course % 360.0

        hdop = _to_finite_float(getattr(msg, "horizontal_dil", None))

        return lat, lng, speed, orientation, hdop
    except (pynmea2.ParseError, ValueError, KeyError, AttributeError):
        lat, lng = extract_lat_lng(line)
        return lat, lng, None, None, None


def _read_gps_direct_serial(port=None, baudrate=None):
    global _has_valid_fix

    target_port = port or os.getenv("GPS_SERIAL_PORT", DEFAULT_GPS_PORT)
    target_baudrate = int(baudrate or os.getenv("GPS_BAUDRATE", str(DEFAULT_GPS_BAUDRATE)))

    with _serial_lock:
        try:
            ser = _get_serial_connection(target_port, target_baudrate)

            # Evitar leer tramas viejas si el buffer acumuló demasiado
            if ser.in_waiting > 4096:
                ser.reset_input_buffer()

            got_fix = False
            deadline = time.monotonic() + 0.8
            lines_read = 0

            while lines_read < 25 and time.monotonic() < deadline:
                raw_line = ser.readline()
                if not raw_line:
                    break

                lines_read += 1
                line = raw_line.decode("ascii", errors="replace").strip()
                if not line:
                    continue

                lat, lng, speed, orientation, hdop = _parse_nmea_line(line)

                if orientation is not None:
                    last_known_location["orientation"] = orientation
                if speed is not None:
                    last_known_location["speed"] = speed
                if hdop is not None:
                    last_known_location["hdop"] = round(hdop, 2)
                    # Estimación aproximada en metros si no hay epx/epy (UERE ~2.5m)
                    last_known_location["error_m"] = round(hdop * 2.5, 2)
                if _is_valid_coords(lat, lng):
                    last_known_location["lat"] = lat
                    last_known_location["lng"] = lng
                    last_known_location["fix_mode"] = "SERIAL"
                    last_known_location["fix_monotonic"] = time.monotonic()
                    got_fix = True
                    _has_valid_fix = True

                # Si ya tenemos fix y no quedan bytes pendientes, devolvemos de inmediato
                if got_fix and ser.in_waiting == 0:
                    break

            if got_fix:
                print(json.dumps(last_known_location, indent=4))
                return dict(last_known_location)

            if _has_valid_fix:
                return dict(last_known_location)

            return None
        except serial.SerialException as e:
            _log_throttled(f"No se pudo leer el puerto serial GPS ({target_port}): {e}")
            _close_serial_unlocked()
            return None
        except Exception as e:
            _log_throttled(f"Error al leer datos GPS serial: {e}")
            return None


def read_gps_from_serial(port=None, baudrate=None):
    global _last_read_monotonic, _last_read_result

    if disable_gps:
        return None

    now = time.monotonic()
    with _read_cache_lock:
        if (now - _last_read_monotonic) < _CACHE_TTL_SECONDS:
            return dict(_last_read_result) if _last_read_result is not None else None

    if is_simulation_mode or simulate_gps:
        result = _generate_simulated_gps_update()
    else:
        source = os.getenv("GPS_SOURCE", DEFAULT_GPS_SOURCE).strip().lower()
        result = None

        if source in ("auto", "gpsd"):
            try:
                result = read_gps_from_gpsd()
            except OSError as e:
                if source == "gpsd":
                    _log_throttled(f"No se pudo conectar a gpsd: {e}")
                    result = None
                else:
                    # En modo 'auto', si gpsd no está corriendo, intentamos lectura serial directa
                    _log_throttled(
                        f"gpsd no disponible ({e}), intentando puerto serial directo..."
                    )
                    result = _read_gps_direct_serial(port=port, baudrate=baudrate)
        else:
            result = _read_gps_direct_serial(port=port, baudrate=baudrate)

    with _read_cache_lock:
        _last_read_monotonic = time.monotonic()
        _last_read_result = dict(result) if result is not None else None

    return result


if __name__ == "__main__":
    print(read_gps_from_serial())
