import json
import math
import os
import random
import re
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

DEFAULT_GPS_PORT = os.getenv("GPS_SERIAL_PORT", "/dev/ttyACM0")
DEFAULT_GPS_BAUDRATE = int(os.getenv("GPS_BAUDRATE", "115200"))

# Variable global para almacenar la última ubicación conocida
last_known_location = {
    "lat": 8.297190438715472,
    "lng": -62.71175014484465,
    "speed": 0.0,
    "orientation": 0.0,
}

_has_valid_fix = False
_serial_conn = None
_serial_config = (None, None)
_serial_lock = threading.Lock()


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


def _generate_simulated_gps_update():
    latitude_variance = (random.random() - 0.5) * 0.0002
    longitude_variance = (random.random() - 0.5) * 0.0002
    orientation_variance = (random.random() - 0.5) * 5.0
    speed_variance = (random.random() - 0.5) * 0.2

    last_known_location["lat"] += latitude_variance
    last_known_location["lng"] += longitude_variance
    last_known_location["orientation"] = (
        last_known_location["orientation"] + orientation_variance + 360.0
    ) % 360.0
    last_known_location["speed"] = max(0.0, last_known_location["speed"] + speed_variance)
    return dict(last_known_location)


def _get_serial_connection(port, baudrate):
    global _serial_conn, _serial_config

    if (
        _serial_conn is not None
        and _serial_conn.is_open
        and _serial_config == (port, baudrate)
    ):
        return _serial_conn

    close_gps_serial()
    _serial_conn = serial.Serial(port, baudrate, timeout=0.5)
    _serial_config = (port, baudrate)
    return _serial_conn


def close_gps_serial():
    """Cierra la conexión serial del GPS de forma segura."""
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


def _parse_nmea_line(line):
    """Retorna (lat, lng, speed, orientation) extraídos de una línea serial."""
    orientation = extract_orientation(line)
    if orientation is not None:
        return None, None, None, orientation

    lat = None
    lng = None
    speed = None

    try:
        msg = pynmea2.parse(line)
        sentence_type = getattr(msg, "sentence_type", "")

        # Ignorar tramas sin fix válido
        if sentence_type == "GGA" and str(getattr(msg, "gps_qual", "0")) == "0":
            return None, None, None, None
        if sentence_type == "RMC" and getattr(msg, "status", "V") != "A":
            return None, None, None, None

        if hasattr(msg, "latitude") and hasattr(msg, "longitude"):
            if _is_valid_coords(msg.latitude, msg.longitude):
                lat, lng = float(msg.latitude), float(msg.longitude)

        if lat is None or lng is None:
            lat, lng = extract_lat_lng(line)

        raw_speed = getattr(msg, "spd_over_grnd", None)
        if raw_speed is not None and raw_speed != "":
            try:
                speed = float(raw_speed)
            except (TypeError, ValueError):
                speed = None

        raw_course = getattr(msg, "true_course", None)
        if raw_course is not None and raw_course != "":
            try:
                orientation = float(raw_course) % 360.0
            except (TypeError, ValueError):
                orientation = None

        return lat, lng, speed, orientation
    except (pynmea2.ParseError, ValueError, KeyError, AttributeError):
        lat, lng = extract_lat_lng(line)
        return lat, lng, None, None


def read_gps_from_serial(port=None, baudrate=None):
    global _has_valid_fix

    if disable_gps:
        return None

    if is_simulation_mode or simulate_gps:
        return _generate_simulated_gps_update()

    target_port = port or DEFAULT_GPS_PORT
    target_baudrate = baudrate or DEFAULT_GPS_BAUDRATE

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

                lat, lng, speed, orientation = _parse_nmea_line(line)

                if orientation is not None:
                    last_known_location["orientation"] = orientation
                if speed is not None:
                    last_known_location["speed"] = speed
                if _is_valid_coords(lat, lng):
                    last_known_location["lat"] = lat
                    last_known_location["lng"] = lng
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
            print(f"No se pudo leer el puerto serial GPS ({target_port}): {e}")
            close_gps_serial()
            return None
        except Exception as e:
            print(f"Error al leer datos GPS: {e}")
            return None


if __name__ == "__main__":
    print(read_gps_from_serial())
