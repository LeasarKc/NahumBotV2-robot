import csv
from datetime import datetime
import math
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional

DEFAULT_TRAJECTORY_FILE = "trayectoria.csv"

CSV_HEADERS = [
    "timestamp",
    "lat",
    "lng",
    "alt_m",
    "error_m",
    "epx_m",
    "epy_m",
    "epv_m",
    "hdop",
    "pdop",
    "sats_used",
    "sats_visible",
    "snr_avg_db",
    "fix_mode",
    "speed_ms",
    "orientation_deg",
    "delta_m",
    "total_m",
    "age_s",
    "outlier",
]

OUTLIER_MAX_SPEED_MS = 15.0
OUTLIER_MAX_ERROR_M = 25.0


def _haversine_meters(lat1: float, lng1: float, lat2: float, lng2: float) -> float:
    r = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lng2 - lng1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    return r * c


def _fmt(value: Any, decimals: int = 2) -> str:
    if value is None or value == "":
        return ""
    try:
        num = float(value)
        if not math.isfinite(num):
            return ""
        return f"{num:.{decimals}f}"
    except (TypeError, ValueError):
        return ""


def _fmt_int(value: Any) -> str:
    if value is None or value == "":
        return ""
    try:
        return str(int(value))
    except (TypeError, ValueError):
        return ""


def _parse_float(value: Any) -> Optional[float]:
    if value is None or value == "":
        return None
    try:
        num = float(value)
        return num if math.isfinite(num) else None
    except (TypeError, ValueError):
        return None


def _parse_int(value: Any) -> Optional[int]:
    if value is None or value == "":
        return None
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return None


def _ensure_csv_header(file_path: str) -> None:
    abs_path = os.path.abspath(file_path)
    parent = os.path.dirname(abs_path)
    if parent:
        os.makedirs(parent, exist_ok=True)

    needs_header = (not os.path.exists(file_path)) or os.path.getsize(file_path) == 0
    if needs_header:
        with open(file_path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADERS)
            f.flush()


def build_trajectory_row(
    gps_location: Optional[dict],
    timestamp: Optional[datetime] = None,
    delta_m: Optional[float] = None,
    total_m: Optional[float] = None,
    age_s: Optional[float] = None,
    outlier: bool = False,
) -> List[str]:
    ts = (timestamp or datetime.now()).strftime("%Y-%m-%d %H:%M:%S")

    if gps_location is None:
        return [
            ts,
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "NO_FIX",
            "",
            "",
            "",
            _fmt(total_m, 2),
            _fmt(age_s, 2),
            "false",
        ]

    return [
        ts,
        _fmt(gps_location.get("lat"), 6),
        _fmt(gps_location.get("lng"), 6),
        _fmt(gps_location.get("alt"), 2),
        _fmt(gps_location.get("error_m"), 2),
        _fmt(gps_location.get("epx"), 2),
        _fmt(gps_location.get("epy"), 2),
        _fmt(gps_location.get("epv"), 2),
        _fmt(gps_location.get("hdop"), 2),
        _fmt(gps_location.get("pdop"), 2),
        _fmt_int(gps_location.get("sats_used")),
        _fmt_int(gps_location.get("sats_visible")),
        _fmt(gps_location.get("snr_avg"), 1),
        str(gps_location.get("fix_mode") or "UNKNOWN"),
        _fmt(gps_location.get("speed"), 2),
        _fmt(gps_location.get("orientation"), 2),
        _fmt(delta_m, 2),
        _fmt(total_m, 2),
        _fmt(age_s, 2),
        "true" if outlier else "false",
    ]


def log_trajectory_entry(
    gps_location: Optional[dict],
    file_path: str = DEFAULT_TRAJECTORY_FILE,
    timestamp: Optional[datetime] = None,
    delta_m: Optional[float] = None,
    total_m: Optional[float] = None,
    age_s: Optional[float] = None,
    outlier: bool = False,
) -> List[str]:
    """Agrega una fila CSV con fecha/hora, coordenadas y estadísticas al archivo de trayectoria."""
    _ensure_csv_header(file_path)
    row = build_trajectory_row(
        gps_location,
        timestamp=timestamp,
        delta_m=delta_m,
        total_m=total_m,
        age_s=age_s,
        outlier=outlier,
    )
    with open(file_path, "a", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(row)
        f.flush()
    return row


def summarize_trajectory_rows(rows: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    if not rows:
        return None

    total_samples = len(rows)
    samples_with_fix = 0
    samples_no_fix = 0
    fix_modes: Dict[str, int] = {}
    errors: List[float] = []
    hdops: List[float] = []
    sats_used_list: List[int] = []
    snr_list: List[float] = []
    speeds: List[float] = []
    outliers_count = 0
    signal_drops_count = 0
    max_signal_drop_s = 0
    current_drop = 0
    total_distance_m = 0.0

    for row in rows:
        mode = str(row.get("fix_mode") or "NO_FIX")
        fix_modes[mode] = fix_modes.get(mode, 0) + 1

        lat = row.get("lat")
        lng = row.get("lng")
        if lat is not None and lng is not None and mode != "NO_FIX":
            samples_with_fix += 1
            if current_drop > 0:
                max_signal_drop_s = max(max_signal_drop_s, current_drop)
                current_drop = 0
        else:
            samples_no_fix += 1
            if current_drop == 0:
                signal_drops_count += 1
            current_drop += 1

        err = row.get("error_m")
        if err is not None:
            errors.append(err)

        hdop = row.get("hdop")
        if hdop is not None:
            hdops.append(hdop)

        sats = row.get("sats_used")
        if sats is not None:
            sats_used_list.append(sats)

        snr = row.get("snr_avg_db")
        if snr is not None:
            snr_list.append(snr)

        spd = row.get("speed_ms")
        if spd is not None:
            speeds.append(spd)

        tot = row.get("total_m")
        if tot is not None:
            total_distance_m = max(total_distance_m, tot)

        if row.get("outlier") is True:
            outliers_count += 1

    if current_drop > 0:
        max_signal_drop_s = max(max_signal_drop_s, current_drop)

    error_min = round(min(errors), 2) if errors else None
    error_avg = round(sum(errors) / len(errors), 2) if errors else None
    error_max = round(max(errors), 2) if errors else None
    error_p95 = None
    if errors:
        sorted_errors = sorted(errors)
        p95_idx = min(len(sorted_errors) - 1, max(0, math.ceil(0.95 * len(sorted_errors)) - 1))
        error_p95 = round(sorted_errors[p95_idx], 2)

    return {
        "started_at": rows[0].get("timestamp"),
        "ended_at": rows[-1].get("timestamp"),
        "total_samples": total_samples,
        "samples_with_fix": samples_with_fix,
        "samples_no_fix": samples_no_fix,
        "fix_availability_pct": round((samples_with_fix / total_samples) * 100.0, 2),
        "fix_modes": fix_modes,
        "error_m_min": error_min,
        "error_m_avg": error_avg,
        "error_m_max": error_max,
        "error_m_p95": error_p95,
        "hdop_avg": round(sum(hdops) / len(hdops), 2) if hdops else None,
        "sats_used_avg": round(sum(sats_used_list) / len(sats_used_list), 2) if sats_used_list else None,
        "snr_avg_db": round(sum(snr_list) / len(snr_list), 1) if snr_list else None,
        "total_distance_m": round(total_distance_m, 2),
        "speed_avg_ms": round(sum(speeds) / len(speeds), 2) if speeds else None,
        "speed_max_ms": round(max(speeds), 2) if speeds else None,
        "outliers_count": outliers_count,
        "signal_drops_count": signal_drops_count,
        "max_signal_drop_s": max_signal_drop_s,
    }


def read_trajectory_csv(file_path: str = DEFAULT_TRAJECTORY_FILE) -> Dict[str, Any]:
    """Lee el archivo CSV de trayectoria y retorna contenido crudo, filas parseadas y resumen."""
    filename = os.path.basename(file_path)
    if not os.path.exists(file_path):
        return {
            "exists": False,
            "filename": filename,
            "csv": "",
            "rows": [],
            "summary": None,
        }

    with open(file_path, "r", encoding="utf-8", newline="") as f:
        raw_csv = f.read()

    rows: List[Dict[str, Any]] = []
    reader = csv.DictReader(raw_csv.splitlines())
    for raw_row in reader:
        if not raw_row or not raw_row.get("timestamp"):
            continue
        rows.append(
            {
                "timestamp": raw_row.get("timestamp", ""),
                "lat": _parse_float(raw_row.get("lat")),
                "lng": _parse_float(raw_row.get("lng")),
                "alt_m": _parse_float(raw_row.get("alt_m")),
                "error_m": _parse_float(raw_row.get("error_m")),
                "epx_m": _parse_float(raw_row.get("epx_m")),
                "epy_m": _parse_float(raw_row.get("epy_m")),
                "epv_m": _parse_float(raw_row.get("epv_m")),
                "hdop": _parse_float(raw_row.get("hdop")),
                "pdop": _parse_float(raw_row.get("pdop")),
                "sats_used": _parse_int(raw_row.get("sats_used")),
                "sats_visible": _parse_int(raw_row.get("sats_visible")),
                "snr_avg_db": _parse_float(raw_row.get("snr_avg_db")),
                "fix_mode": raw_row.get("fix_mode") or "NO_FIX",
                "speed_ms": _parse_float(raw_row.get("speed_ms")),
                "orientation_deg": _parse_float(raw_row.get("orientation_deg")),
                "delta_m": _parse_float(raw_row.get("delta_m")),
                "total_m": _parse_float(raw_row.get("total_m")),
                "age_s": _parse_float(raw_row.get("age_s")),
                "outlier": str(raw_row.get("outlier", "")).strip().lower() == "true",
            }
        )

    return {
        "exists": True,
        "filename": filename,
        "csv": raw_csv,
        "rows": rows,
        "summary": summarize_trajectory_rows(rows),
    }


class TrajectoryLogger:
    """Registra la trayectoria GPS en un archivo CSV cada 1 segundo en segundo plano."""

    def __init__(
        self,
        reader_fn: Callable[[], Optional[dict]],
        file_path: str = DEFAULT_TRAJECTORY_FILE,
        interval_seconds: float = 1.0,
    ) -> None:
        self._reader_fn = reader_fn
        self._file_path = file_path
        self._interval = max(0.1, float(interval_seconds))
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_fix_coords: Optional[tuple] = None
        self._last_fix_time: Optional[float] = None
        self._total_distance_m: float = 0.0
        self._has_received_first_fix: bool = False

    @property
    def file_path(self) -> str:
        return self._file_path

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return

        self._stop_event.clear()
        self._last_fix_coords = None
        self._last_fix_time = None
        self._total_distance_m = 0.0
        self._has_received_first_fix = False

        abs_path = os.path.abspath(self._file_path)
        print(
            f"Registro de trayectoria CSV activado: esperando primer fix GPS para escribir cada {self._interval:.1f}s en {abs_path}"
        )
        self._thread = threading.Thread(
            target=self._run_loop,
            name="trajectory-logger",
            daemon=True,
        )
        self._thread.start()

    def _run_loop(self) -> None:
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                now_mono = time.monotonic()
                gps_location = self._reader_fn()
                delta_m = None
                age_s = None
                is_outlier = False

                if gps_location is None and not self._has_received_first_fix:
                    # No escribir nada hasta obtener el primer fix válido
                    pass
                else:
                    if gps_location is not None:
                        if not self._has_received_first_fix:
                            self._has_received_first_fix = True
                            print(
                                f"Primer fix GPS recibido; iniciando registro en {os.path.abspath(self._file_path)}"
                            )

                        lat = float(gps_location["lat"])
                        lng = float(gps_location["lng"])
                        fix_mono = gps_location.get("fix_monotonic")
                        if fix_mono is not None:
                            age_s = max(0.0, now_mono - float(fix_mono))
                        else:
                            age_s = 0.0

                        if self._last_fix_coords is not None and self._last_fix_time is not None:
                            delta_m = _haversine_meters(
                                self._last_fix_coords[0],
                                self._last_fix_coords[1],
                                lat,
                                lng,
                            )
                            dt = max(0.1, now_mono - self._last_fix_time)
                            implied_speed = delta_m / dt
                            err_m = gps_location.get("error_m")
                            if implied_speed > OUTLIER_MAX_SPEED_MS or (
                                err_m is not None and float(err_m) > OUTLIER_MAX_ERROR_M
                            ):
                                is_outlier = True
                            else:
                                self._total_distance_m += delta_m
                        else:
                            delta_m = 0.0
                            err_m = gps_location.get("error_m")
                            if err_m is not None and float(err_m) > OUTLIER_MAX_ERROR_M:
                                is_outlier = True

                        self._last_fix_coords = (lat, lng)
                        self._last_fix_time = now_mono
                    elif self._last_fix_time is not None:
                        age_s = max(0.0, now_mono - self._last_fix_time)

                    log_trajectory_entry(
                        gps_location,
                        file_path=self._file_path,
                        delta_m=delta_m,
                        total_m=self._total_distance_m,
                        age_s=age_s,
                        outlier=is_outlier,
                    )
            except Exception as e:
                print(f"Error registrando punto en {self._file_path}: {e}")

            next_tick += self._interval
            sleep_for = next_tick - time.monotonic()
            if sleep_for < 0:
                next_tick = time.monotonic()
                sleep_for = 0.05

            self._stop_event.wait(sleep_for)

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None

        try:
            data = read_trajectory_csv(self._file_path)
            summary = data.get("summary")
            if summary:
                print(
                    f"Resumen trayectoria ({self._file_path}): "
                    f"muestras={summary['total_samples']} | "
                    f"fix={summary['fix_availability_pct']}% | "
                    f"distancia={summary['total_distance_m']}m | "
                    f"error_avg={summary['error_m_avg']}m | "
                    f"error_p95={summary['error_m_p95']}m | "
                    f"outliers={summary['outliers_count']}"
                )
        except Exception:
            pass
