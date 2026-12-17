#!/usr/bin/env python3
"""Nodo ROS 2 para LiDARs LDROBOT DTOF (STL-19P / LD19 / LD06 / FHL-LD20) sobre USB/UART."""

import glob
import math
import struct
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PACKET_HEADER = 0x54
PACKET_VER_LEN = 0x2C
PACKET_SIZE = 47
POINTS_PER_PACKET = 12


def _build_crc8_table(poly: int = 0x4D) -> Tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ poly) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
        table.append(crc)
    return tuple(table)


CRC8_TABLE = _build_crc8_table(0x4D)


def compute_crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc = CRC8_TABLE[(crc ^ byte) & 0xFF]
    return crc


def parse_ldlidar_packet(packet: bytes) -> Optional[Tuple[float, float, float, List[Tuple[float, float, int]]]]:
    """Valida CRC-8 y parsea un paquete binario de 47 bytes de LDROBOT (LD19/STL-19P/LD20).

    Retorna:
      (speed_deg_s, start_angle_deg, end_angle_deg, [(angle_deg, dist_m, intensity), ...])
      o None si cabecera o CRC son inválidos.
    """
    if len(packet) != PACKET_SIZE:
        return None
    if packet[0] != PACKET_HEADER or packet[1] != PACKET_VER_LEN:
        return None
    if compute_crc8(packet[:-1]) != packet[-1]:
        return None

    speed_deg_s, start_raw = struct.unpack_from("<HH", packet, 2)
    end_raw, _timestamp = struct.unpack_from("<HH", packet, 42)

    start_deg = start_raw / 100.0
    end_deg = end_raw / 100.0
    angle_diff = (end_deg - start_deg) % 360.0
    step_deg = angle_diff / (POINTS_PER_PACKET - 1) if POINTS_PER_PACKET > 1 else 0.0

    points: List[Tuple[float, float, int]] = []
    offset = 6
    for i in range(POINTS_PER_PACKET):
        dist_mm, intensity = struct.unpack_from("<HB", packet, offset)
        offset += 3
        angle_deg = (start_deg + i * step_deg) % 360.0
        points.append((angle_deg, dist_mm / 1000.0, intensity))

    return float(speed_deg_s), start_deg, end_deg, points


def detect_lidar_port(preferred: str = "auto") -> Optional[str]:
    if preferred and preferred.lower() != "auto":
        return preferred
    candidates = sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
    return candidates[0] if candidates else None


class LdLidarNode(Node):
    """Lee paquetes de LD19/STL-19P/LD20 y publica sensor_msgs/LaserScan en /scan."""

    def __init__(self) -> None:
        super().__init__("ldlidar_node")

        self.declare_parameter("port", "auto")
        self.declare_parameter("baudrate", 230400)
        self.declare_parameter("frame_id", "lidar_link")
        self.declare_parameter("range_min", 0.05)
        self.declare_parameter("range_max", 12.0)
        self.declare_parameter("min_intensity", 15)
        self.declare_parameter("num_bins", 360)
        self.declare_parameter("angle_offset_deg", 0.0)
        self.declare_parameter("clockwise_to_ccw", True)

        self.port_param = str(self.get_parameter("port").value).strip()
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)
        self.min_intensity = int(self.get_parameter("min_intensity").value)
        self.num_bins = max(90, int(self.get_parameter("num_bins").value))
        self.angle_offset_deg = float(self.get_parameter("angle_offset_deg").value)
        self.clockwise_to_ccw = bool(self.get_parameter("clockwise_to_ccw").value)

        self._pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self._stop_event = threading.Event()
        self._reader_thread = threading.Thread(target=self._reader_loop, name="ldlidar-serial", daemon=True)
        self._reader_thread.start()

        self.get_logger().info(
            f"ldlidar_node iniciado (port={self.port_param}, baud={self.baudrate}, "
            f"rango={self.range_min:.2f}-{self.range_max:.1f}m, bins={self.num_bins})."
        )

    def _publish_revolution(self, ranges: List[float], intensities: List[float], scan_time: float) -> None:
        if not rclpy.ok():
            return
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = (2.0 * math.pi) / self.num_bins
        msg.scan_time = float(scan_time)
        msg.time_increment = float(scan_time) / self.num_bins
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges
        msg.intensities = intensities
        self._pub.publish(msg)

    def _reader_loop(self) -> None:
        import serial

        last_warn = 0.0
        while not self._stop_event.is_set():
            port = detect_lidar_port(self.port_param)
            if not port:
                now = time.monotonic()
                if now - last_warn > 5.0:
                    self.get_logger().warning(
                        "Esperando LiDAR USB (/dev/ttyUSB* o /dev/ttyACM*)... Conecta el adaptador USB del LD19/LD20."
                    )
                    last_warn = now
                self._stop_event.wait(1.0)
                continue

            ser = None
            try:
                ser = serial.Serial(port, self.baudrate, timeout=0.5)
                self.get_logger().info(f"LiDAR conectado en {port} @ {self.baudrate} baud.")

                buf = bytearray()
                ranges = [float("inf")] * self.num_bins
                intensities = [0.0] * self.num_bins
                prev_start_deg: Optional[float] = None
                rev_start_time = time.monotonic()

                while not self._stop_event.is_set():
                    chunk = ser.read(512)
                    if not chunk:
                        continue
                    buf.extend(chunk)

                    while len(buf) >= PACKET_SIZE:
                        # Alinear con cabecera 0x54 0x2C
                        idx = buf.find(bytes([PACKET_HEADER, PACKET_VER_LEN]))
                        if idx == -1:
                            del buf[:-1]
                            break
                        if idx > 0:
                            del buf[:idx]
                        if len(buf) < PACKET_SIZE:
                            break

                        raw_pkt = bytes(buf[:PACKET_SIZE])
                        parsed = parse_ldlidar_packet(raw_pkt)
                        if parsed is None:
                            # Falsa cabecera: avanzar 1 byte y seguir buscando
                            del buf[0]
                            continue

                        del buf[:PACKET_SIZE]
                        _speed, start_deg, _end_deg, pts = parsed

                        # Detectar cruce de 360° -> 0° para publicar una vuelta completa
                        if prev_start_deg is not None and start_deg < prev_start_deg - 180.0:
                            now = time.monotonic()
                            scan_time = max(0.02, min(1.0, now - rev_start_time))
                            self._publish_revolution(ranges, intensities, scan_time)
                            ranges = [float("inf")] * self.num_bins
                            intensities = [0.0] * self.num_bins
                            rev_start_time = now
                        prev_start_deg = start_deg

                        for angle_deg, dist_m, intensity in pts:
                            if dist_m < self.range_min or dist_m > self.range_max:
                                continue
                            if intensity < self.min_intensity:
                                continue

                            # LDLiDAR mide en sentido horario; ROS 2 REP-103 usa antihorario [-pi, pi)
                            ros_deg = (-angle_deg if self.clockwise_to_ccw else angle_deg) + self.angle_offset_deg
                            ros_deg = ((ros_deg + 180.0) % 360.0) - 180.0
                            bin_idx = int(((ros_deg + 180.0) / 360.0) * self.num_bins) % self.num_bins
                            if dist_m < ranges[bin_idx]:
                                ranges[bin_idx] = dist_m
                                intensities[bin_idx] = float(intensity)

            except Exception as exc:
                self.get_logger().warning(f"Conexión LiDAR en {port} interrumpida ({exc}). Reintentando en 2s...")
                self._stop_event.wait(2.0)
            finally:
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass

    def close(self) -> None:
        self._stop_event.set()
        self._reader_thread.join(timeout=2.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LdLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
