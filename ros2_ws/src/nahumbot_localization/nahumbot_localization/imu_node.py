#!/usr/bin/env python3
"""Nodo ROS 2 de IMU/Brújula para OzzMaker BerryGPS-IMU (v3 LSM9DS1 / v4 LSM6DSL+LIS3MDL / sim)."""

import math
import struct
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField

GRAVITY_MS2 = 9.80665


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convierte ángulos Euler (radianes) a cuaternión (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


def quaternion_to_yaw_deg(x: float, y: float, z: float, w: float) -> float:
    """Extrae el rumbo en grados [0, 360) desde un cuaternión."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw_rad = math.atan2(siny_cosp, cosy_cosp)
    return (math.degrees(yaw_rad) + 360.0) % 360.0


class _BerryImuDriver:
    """Auto-detecta BerryGPS-IMU v4 (LSM6DSL + LIS3MDL) o v3 (LSM9DS1) en I2C."""

    def __init__(self, bus_num: int = 1, logger=None):
        import smbus2

        self._bus = smbus2.SMBus(bus_num)
        self._logger = logger
        self.variant = "none"
        self._ag_addr: Optional[int] = None
        self._mag_addr: Optional[int] = None
        self._detect_and_init()

    def _read_u8(self, addr: int, reg: int) -> Optional[int]:
        try:
            return self._bus.read_byte_data(addr, reg)
        except OSError:
            return None

    def _detect_and_init(self) -> None:
        # Detectar acelerómetro/giroscopio (0x6A o 0x6B)
        for addr in (0x6A, 0x6B):
            who = self._read_u8(addr, 0x0F)
            if who == 0x6A:  # LSM6DSL (BerryGPS-IMU v4)
                self._ag_addr = addr
                self.variant = "berry_v4_lsm6dsl"
                # CTRL1_XL = 104 Hz, ±2g (0x40); CTRL2_G = 104 Hz, 250 dps (0x40)
                self._bus.write_byte_data(addr, 0x10, 0x40)
                self._bus.write_byte_data(addr, 0x11, 0x40)
                break
            if who == 0x68:  # LSM9DS1 (BerryGPS-IMU v3)
                self._ag_addr = addr
                self.variant = "berry_v3_lsm9ds1"
                # CTRL_REG1_G = 119 Hz, 245 dps (0x60); CTRL_REG6_XL = 119 Hz, ±2g (0x60)
                self._bus.write_byte_data(addr, 0x10, 0x60)
                self._bus.write_byte_data(addr, 0x20, 0x60)
                break

        # Detectar magnetómetro (LIS3MDL / LSM9DS1 mag en 0x1C o 0x1E)
        for addr in (0x1C, 0x1E):
            who = self._read_u8(addr, 0x0F)
            if who == 0x3D:
                self._mag_addr = addr
                # Modo continuo, ultra-high performance XY/Z, ±4 gauss
                self._bus.write_byte_data(addr, 0x20, 0x70)  # CTRL_REG1
                self._bus.write_byte_data(addr, 0x21, 0x00)  # CTRL_REG2 (±4 gauss)
                self._bus.write_byte_data(addr, 0x22, 0x00)  # CTRL_REG3 (continuous)
                self._bus.write_byte_data(addr, 0x23, 0x0C)  # CTRL_REG4
                break

        if self._logger:
            if self._ag_addr is not None or self._mag_addr is not None:
                self._logger.info(
                    f"BerryGPS-IMU detectado ({self.variant}, ag={hex(self._ag_addr) if self._ag_addr else None}, "
                    f"mag={hex(self._mag_addr) if self._mag_addr else None})."
                )
            else:
                self._logger.warning(
                    "No se detectó BerryGPS-IMU en I2C (/dev/i2c-1). "
                    "Verifica conexión física del HAT y 'i2cdetect -y 1'."
                )

    @property
    def available(self) -> bool:
        return self._ag_addr is not None or self._mag_addr is not None

    def read_sample(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
        """Retorna (accel_ms2, gyro_rads, mag_tesla)."""
        ax = ay = az = 0.0
        gx = gy = gz = 0.0
        mx = my = mz = 0.0

        if self._ag_addr is not None:
            if self.variant == "berry_v4_lsm6dsl":
                raw_g = bytes(self._bus.read_i2c_block_data(self._ag_addr, 0x22, 6))
                raw_a = bytes(self._bus.read_i2c_block_data(self._ag_addr, 0x28, 6))
                g_scale = math.radians(0.00875)
                a_scale = 0.000061 * GRAVITY_MS2
            else:  # LSM9DS1
                raw_g = bytes(self._bus.read_i2c_block_data(self._ag_addr, 0x18, 6))
                raw_a = bytes(self._bus.read_i2c_block_data(self._ag_addr, 0x28, 6))
                g_scale = math.radians(0.00875)
                a_scale = 0.000061 * GRAVITY_MS2

            gxi, gyi, gzi = struct.unpack("<hhh", raw_g)
            axi, ayi, azi = struct.unpack("<hhh", raw_a)
            gx, gy, gz = gxi * g_scale, gyi * g_scale, gzi * g_scale
            ax, ay, az = axi * a_scale, ayi * a_scale, azi * a_scale

        if self._mag_addr is not None:
            # Bit 7 en dirección de registro habilita auto-incremento en LIS3MDL/LSM9DS1
            raw_m = bytes(self._bus.read_i2c_block_data(self._mag_addr, 0x28 | 0x80, 6))
            mxi, myi, mzi = struct.unpack("<hhh", raw_m)
            # ±4 gauss -> 6842 LSB/gauss; 1 gauss = 1e-4 Tesla
            m_scale = 1e-4 / 6842.0
            mx, my, mz = mxi * m_scale, myi * m_scale, mzi * m_scale

        return (ax, ay, az), (gx, gy, gz), (mx, my, mz)

    def close(self) -> None:
        try:
            self._bus.close()
        except Exception:
            pass


class ImuNode(Node):
    def __init__(self) -> None:
        super().__init__("imu_node")

        self.declare_parameter("use_sim", True)
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("magnetic_declination_deg", 0.0)
        self.declare_parameter("mag_offset_x", 0.0)
        self.declare_parameter("mag_offset_y", 0.0)
        self.declare_parameter("mag_offset_z", 0.0)

        self.use_sim = bool(self.get_parameter("use_sim").value)
        self.i2c_bus = int(self.get_parameter("i2c_bus").value)
        rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.declination_rad = math.radians(float(self.get_parameter("magnetic_declination_deg").value))
        self.mag_offset = (
            float(self.get_parameter("mag_offset_x").value),
            float(self.get_parameter("mag_offset_y").value),
            float(self.get_parameter("mag_offset_z").value),
        )

        self._imu_pub = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self._mag_pub = self.create_publisher(MagneticField, "/imu/mag", qos_profile_sensor_data)

        self._driver: Optional[_BerryImuDriver] = None
        self._t0 = time.monotonic()

        if self.use_sim:
            self.get_logger().info(f"imu_node iniciado en modo simulación ({rate_hz:.0f} Hz).")
        else:
            try:
                self._driver = _BerryImuDriver(bus_num=self.i2c_bus, logger=self.get_logger())
            except Exception as exc:
                self.get_logger().warning(
                    f"No se pudo abrir I2C bus {self.i2c_bus} ({exc}); imu_node quedará inactivo."
                )
                self._driver = None

        self._timer = self.create_timer(1.0 / rate_hz, self._publish_sample)

    def _publish_sample(self) -> None:
        stamp = self.get_clock().now().to_msg()

        if self.use_sim:
            t = time.monotonic() - self._t0
            roll = 0.03 * math.sin(t * 0.7)
            pitch = 0.02 * math.cos(t * 0.5)
            yaw = (t * 0.15) % (2.0 * math.pi)
            ax, ay, az = 0.0, 0.0, GRAVITY_MS2
            gx, gy, gz = 0.0, 0.0, 0.15
            mx = 2.5e-5 * math.cos(yaw)
            my = 2.5e-5 * math.sin(yaw)
            mz = -4.0e-5
        else:
            if self._driver is None or not self._driver.available:
                return
            try:
                (ax, ay, az), (gx, gy, gz), (mx_raw, my_raw, mz_raw) = self._driver.read_sample()
            except OSError:
                return
            mx = mx_raw - self.mag_offset[0]
            my = my_raw - self.mag_offset[1]
            mz = mz_raw - self.mag_offset[2]

            roll = math.atan2(ay, az) if (ay != 0.0 or az != 0.0) else 0.0
            pitch = math.atan2(-ax, math.hypot(ay, az)) if (ax != 0.0 or ay != 0.0 or az != 0.0) else 0.0
            # Rumbo compensado por inclinación
            xh = mx * math.cos(pitch) + mz * math.sin(pitch)
            yh = mx * math.sin(roll) * math.sin(pitch) + my * math.cos(roll) - mz * math.sin(roll) * math.cos(pitch)
            yaw = math.atan2(-yh, xh) + self.declination_rad

        qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

        imu_msg = Imu()
        imu_msg.header.stamp = stamp
        imu_msg.header.frame_id = self.frame_id
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.y = gy
        imu_msg.angular_velocity.z = gz
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az
        self._imu_pub.publish(imu_msg)

        mag_msg = MagneticField()
        mag_msg.header.stamp = stamp
        mag_msg.header.frame_id = self.frame_id
        mag_msg.magnetic_field.x = mx
        mag_msg.magnetic_field.y = my
        mag_msg.magnetic_field.z = mz
        self._mag_pub.publish(mag_msg)

    def close(self) -> None:
        if self._driver is not None:
            self._driver.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuNode()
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
