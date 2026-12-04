import os


def _env_bool(name: str, default: bool = False) -> bool:
    raw = os.getenv(name)
    if raw is None:
        return default
    return raw.strip().lower() in ("1", "true", "yes", "on")


is_simulation_mode = _env_bool("SIMULATION_MODE", False)
is_cam_simulation_mode = _env_bool("CAM_SIMULATION_MODE", False)

# Flags para desactivar módulos individuales (vía CLI run.py o variables de entorno)
disable_motors = _env_bool("DISABLE_MOTORS", False)
disable_gps = _env_bool("DISABLE_GPS", False)
disable_camera = _env_bool("DISABLE_CAMERA", False)
disable_arduino = _env_bool("DISABLE_ARDUINO", False)
disable_waterbomb = _env_bool("DISABLE_WATERBOMB", False)

# Permite simular el GPS aunque el resto esté en modo hardware
simulate_gps = _env_bool("SIMULATE_GPS", False)

# Registro de trayectoria GPS cada segundo en archivo CSV
log_trajectory = _env_bool("LOG_TRAJECTORY", False)
trajectory_log_file = os.getenv("TRAJECTORY_LOG_FILE", "trayectoria.csv")

simulated_base64_image = 'iVBORw0KGgoAAAANSUhEUgAAAAUAAAAFCAYAAACNbyblAAAAHElEQVQI12P4//8/w38GIAXDIBKE0DHxgljNBAAO9TXL0Y4OHwAAAABJRU5ErkJggg=='
