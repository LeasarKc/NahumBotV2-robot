import argparse
import os
import sys

SRC_DIR = os.path.dirname(os.path.abspath(__file__))


def _configure_pythonpath() -> None:
    if SRC_DIR not in sys.path:
        sys.path.insert(0, SRC_DIR)

    existing = os.environ.get("PYTHONPATH", "")
    parts = [p for p in existing.split(os.pathsep) if p]
    if SRC_DIR not in parts:
        os.environ["PYTHONPATH"] = os.pathsep.join([SRC_DIR, *parts])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Ejecuta el servidor FastAPI de NahumBotV2 con control modular por flags."
    )
    parser.add_argument(
        "--host",
        default="0.0.0.0",
        help="Host donde escucha Uvicorn (por defecto: 0.0.0.0)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8050,
        help="Puerto donde escucha Uvicorn (por defecto: 8050)",
    )
    parser.add_argument(
        "--reload",
        action="store_true",
        help="Activa recarga automática de Uvicorn (modo desarrollo)",
    )
    parser.add_argument(
        "--simulation",
        action="store_true",
        help="Activa el modo simulación completo para todos los módulos",
    )
    parser.add_argument(
        "--no-motors",
        "--no_motors",
        dest="no_motors",
        action="store_true",
        help="Desactiva el módulo de motores (no inicializa GPIO ni arma los ESC)",
    )
    parser.add_argument(
        "--no-gps",
        "--no_gps",
        dest="no_gps",
        action="store_true",
        help="Desactiva la lectura serial del módulo GPS",
    )
    parser.add_argument(
        "--no-camera",
        "--no_camera",
        dest="no_camera",
        action="store_true",
        help="Desactiva la captura de cámara OpenCV",
    )
    parser.add_argument(
        "--no-arduino",
        "--no_arduino",
        dest="no_arduino",
        action="store_true",
        help="Desactiva la conexión serial con el Arduino de sensores",
    )
    parser.add_argument(
        "--no-waterbomb",
        "--no_waterbomb",
        dest="no_waterbomb",
        action="store_true",
        help="Desactiva el módulo GPIO de bombas de agua",
    )
    parser.add_argument(
        "--only-gps",
        "--only_gps",
        dest="only_gps",
        action="store_true",
        help="Atajo para activar solo GPS (equivale a --no-motors --no-camera --no-arduino --no-waterbomb)",
    )
    parser.add_argument(
        "--sim-gps",
        "--sim_gps",
        dest="sim_gps",
        action="store_true",
        help="Simula coordenadas GPS aunque el resto esté en modo hardware",
    )
    parser.add_argument(
        "--gps-source",
        "--gps_source",
        dest="gps_source",
        choices=["auto", "gpsd", "serial"],
        default=None,
        help="Fuente del GPS: auto (intenta gpsd y si no serial), gpsd o serial (por defecto: auto)",
    )
    parser.add_argument(
        "--gpsd-host",
        "--gpsd_host",
        dest="gpsd_host",
        default=None,
        help="Host de gpsd (por defecto: 127.0.0.1)",
    )
    parser.add_argument(
        "--gpsd-port",
        "--gpsd_port",
        dest="gpsd_port",
        type=int,
        default=None,
        help="Puerto TCP de gpsd (por defecto: 2947)",
    )
    parser.add_argument(
        "--gps-port",
        "--gps_port",
        dest="gps_port",
        default=None,
        help="Puerto serial del GPS (ej. /dev/ttyACM0, /dev/serial0 o COM3)",
    )
    parser.add_argument(
        "--gps-baudrate",
        "--gps_baudrate",
        dest="gps_baudrate",
        type=int,
        default=None,
        help="Baudrate del GPS (ej. 9600 o 115200)",
    )
    parser.add_argument(
        "--log-trajectory",
        "--log_trajectory",
        dest="log_trajectory",
        action="store_true",
        help="Guarda cada segundo las coordenadas, estadísticas y fecha/hora en trayectoria.csv",
    )
    parser.add_argument(
        "--trajectory-file",
        "--trajectory_file",
        dest="trajectory_file",
        default=None,
        help="Ruta del archivo CSV de trayectoria (por defecto: trayectoria.csv)",
    )
    parser.add_argument(
        "--camera-source",
        "--camera_source",
        dest="camera_source",
        choices=["auto", "picamera2", "opencv"],
        default=None,
        help="Backend de cámara: auto (intenta Picamera2 y luego OpenCV), picamera2 o opencv",
    )
    parser.add_argument(
        "--camera-index",
        "--camera_index",
        dest="camera_index",
        type=int,
        default=None,
        help="Índice de la cámara (por defecto: 0)",
    )
    parser.add_argument(
        "--flip-camera",
        "--flip_camera",
        dest="flip_camera",
        nargs="?",
        const="180",
        default=None,
        choices=["none", "v", "h", "both", "180"],
        help="Voltea la imagen en el robot: sin valor o '180'/'both' rota 180°, 'v' vertical, 'h' horizontal",
    )
    parser.add_argument(
        "--camera-quality",
        "--camera_quality",
        dest="camera_quality",
        type=int,
        default=None,
        help="Calidad JPEG del stream (10-100, por defecto: 85)",
    )
    parser.add_argument(
        "--lens-position",
        "--lens_position",
        dest="lens_position",
        type=float,
        default=None,
        help="Enfoque manual en dioptrías para Pi Camera v3 (0.0 = infinito; si se omite usa autofocus continuo)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    _configure_pythonpath()

    if args.only_gps:
        args.no_motors = True
        args.no_camera = True
        args.no_arduino = True
        args.no_waterbomb = True

    if args.simulation:
        os.environ["SIMULATION_MODE"] = "1"
    if args.no_motors:
        os.environ["DISABLE_MOTORS"] = "1"
    if args.no_gps:
        os.environ["DISABLE_GPS"] = "1"
    if args.no_camera:
        os.environ["DISABLE_CAMERA"] = "1"
    if args.no_arduino:
        os.environ["DISABLE_ARDUINO"] = "1"
    if args.no_waterbomb:
        os.environ["DISABLE_WATERBOMB"] = "1"
    if args.sim_gps:
        os.environ["SIMULATE_GPS"] = "1"
    if args.gps_source:
        os.environ["GPS_SOURCE"] = args.gps_source
    if args.gpsd_host:
        os.environ["GPSD_HOST"] = args.gpsd_host
    if args.gpsd_port is not None:
        os.environ["GPSD_PORT"] = str(args.gpsd_port)
    if args.gps_port:
        os.environ["GPS_SERIAL_PORT"] = args.gps_port
    if args.gps_baudrate is not None:
        os.environ["GPS_BAUDRATE"] = str(args.gps_baudrate)
    if args.log_trajectory:
        os.environ["LOG_TRAJECTORY"] = "1"
    if args.trajectory_file:
        os.environ["TRAJECTORY_LOG_FILE"] = args.trajectory_file
    if args.camera_source:
        os.environ["CAMERA_SOURCE"] = args.camera_source
    if args.camera_index is not None:
        os.environ["CAMERA_INDEX"] = str(args.camera_index)
    if args.flip_camera is not None:
        os.environ["CAMERA_FLIP"] = args.flip_camera
    if args.camera_quality is not None:
        os.environ["CAMERA_JPEG_QUALITY"] = str(args.camera_quality)
    if args.lens_position is not None:
        os.environ["CAMERA_LENS_POSITION"] = str(args.lens_position)

    import uvicorn

    uvicorn.run(
        "server.main:app",
        host=args.host,
        port=args.port,
        reload=args.reload,
    )


if __name__ == "__main__":
    main()
