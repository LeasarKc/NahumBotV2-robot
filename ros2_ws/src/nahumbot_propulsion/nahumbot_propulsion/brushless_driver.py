"""Driver de ESCs bidireccionales para Raspberry Pi 5 (PWM hardware RP1 / lgpio / simulación)."""

import glob
import os
import threading
from time import sleep
from typing import Optional, Tuple

ESC_PIN_LEFT = 18       # Motor izquierdo (Pin físico 12, RP1 PWM0 canal 2)
ESC_PIN_RIGHT = 13      # Motor derecho (Pin físico 33, RP1 PWM0 canal 1)
HW_PWM_CHAN_LEFT = 2    # GPIO 18 -> PWM0_CHAN2
HW_PWM_CHAN_RIGHT = 1   # GPIO 13 -> PWM0_CHAN1

FRAME_PERIOD_US = 20000
FRAME_PERIOD_NS = FRAME_PERIOD_US * 1000
SERVO_FREQ_HZ = 50
MIN_PULSE_US = 1000
NEUTRAL_PULSE_US = 1500
MAX_PULSE_US = 2000
PULSE_SPAN_US = 500


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def twist_to_pulses(
    linear_x: float,
    angular_z: float,
    max_speed_pct: float = 100.0,
    invert_left: bool = False,
    invert_right: bool = False,
) -> Tuple[int, int]:
    """Convierte (linear.x, angular.z) normalizados en [-1, 1] a pulsos PWM (1000..2000 µs).

    Convención ROS 2 (REP-103):
      - linear_x > 0: proa (adelante), < 0: reversa
      - angular_z > 0: giro antihorario (izquierda/babor), < 0: derecha/estribor
    """
    left = clamp(float(linear_x) - float(angular_z), -1.0, 1.0)
    right = clamp(float(linear_x) + float(angular_z), -1.0, 1.0)

    if invert_left:
        left = -left
    if invert_right:
        right = -right

    scale = clamp(float(max_speed_pct), 0.0, 100.0) / 100.0
    p_left = int(round(NEUTRAL_PULSE_US + left * PULSE_SPAN_US * scale))
    p_right = int(round(NEUTRAL_PULSE_US + right * PULSE_SPAN_US * scale))

    p_left = int(clamp(p_left, MIN_PULSE_US, MAX_PULSE_US))
    p_right = int(clamp(p_right, MIN_PULSE_US, MAX_PULSE_US))
    return p_left, p_right


class _MockESC:
    def __init__(self, pin: int):
        self.pin = pin
        self.pulse_us = NEUTRAL_PULSE_US

    def set_pulse_us(self, pulse_us: int) -> None:
        self.pulse_us = int(clamp(pulse_us, MIN_PULSE_US, MAX_PULSE_US))

    def stop_pwm(self) -> None:
        pass


class _SysfsHardwarePWMESC:
    """Controlador de ESC por PWM hardware en Raspberry Pi 5 (/sys/class/pwm, cero jitter)."""

    def __init__(self, chip_path: str, channel: int, pin: int):
        self._chip_path = chip_path
        self._channel = channel
        self.pin = pin
        self._pwm_path = os.path.join(chip_path, f"pwm{channel}")
        self.pulse_us = NEUTRAL_PULSE_US

        if not os.path.exists(self._pwm_path):
            with open(os.path.join(chip_path, "export"), "w", encoding="utf-8") as f:
                f.write(str(channel))

        required_files = [
            os.path.join(self._pwm_path, name)
            for name in ("enable", "period", "duty_cycle")
        ]
        for _ in range(40):
            if all(os.path.exists(p) and os.access(p, os.W_OK) for p in required_files):
                break
            sleep(0.05)

        self._write("enable", "0")
        self._write("period", str(FRAME_PERIOD_NS))
        self._write("duty_cycle", str(NEUTRAL_PULSE_US * 1000))
        self._write("enable", "1")

    def _write(self, filename: str, value: str) -> None:
        with open(os.path.join(self._pwm_path, filename), "w", encoding="utf-8") as f:
            f.write(value)

    def set_pulse_us(self, pulse_us: int) -> None:
        pulse_us = int(clamp(round(pulse_us), MIN_PULSE_US, MAX_PULSE_US))
        self._write("duty_cycle", str(pulse_us * 1000))
        self.pulse_us = pulse_us

    def stop_pwm(self) -> None:
        try:
            self._write("duty_cycle", str(NEUTRAL_PULSE_US * 1000))
            sleep(0.05)
            self._write("enable", "0")
        except Exception:
            pass


class _LGPIOESC:
    """Controlador de ESC con lgpio.tx_servo a 50 Hz."""

    def __init__(self, handle, pin: int, lgpio_mod):
        self._handle = handle
        self.pin = pin
        self._lgpio = lgpio_mod
        self.pulse_us = NEUTRAL_PULSE_US
        self._lgpio.gpio_claim_output(self._handle, self.pin, 0)
        self.set_pulse_us(NEUTRAL_PULSE_US)

    def set_pulse_us(self, pulse_us: int) -> None:
        pulse_us = int(clamp(round(pulse_us), MIN_PULSE_US, MAX_PULSE_US))
        self._lgpio.tx_servo(self._handle, self.pin, pulse_us, SERVO_FREQ_HZ, 0, 0)
        self.pulse_us = pulse_us

    def stop_pwm(self) -> None:
        self._lgpio.tx_servo(self._handle, self.pin, 0, SERVO_FREQ_HZ, 0, 0)


def _find_rp1_hardware_pwm_chip() -> Optional[str]:
    """Detecta el pwmchip RP1 de 4 canales en Raspberry Pi 5 si el overlay pwm-2chan está activo."""
    if os.getenv("DISABLE_HARDWARE_PWM", "").strip().lower() in ("1", "true", "yes"):
        return None

    for chip_path in sorted(glob.glob("/sys/class/pwm/pwmchip*")):
        try:
            real_path = os.path.realpath(chip_path)
            if "1f00098000.pwm" not in real_path:
                continue
            with open(os.path.join(chip_path, "npwm"), "r", encoding="utf-8") as f:
                npwm = int(f.read().strip())
            if npwm >= 4 and os.access(os.path.join(chip_path, "export"), os.W_OK):
                return chip_path
        except Exception:
            continue
    return None


def _is_reversing(current_us: int, target_us: int) -> bool:
    return (current_us > NEUTRAL_PULSE_US and target_us < NEUTRAL_PULSE_US) or (
        current_us < NEUTRAL_PULSE_US and target_us > NEUTRAL_PULSE_US
    )


class BrushlessController:
    """Controlador thread-safe de 2 ESCs bidireccionales sin efectos secundarios al importar."""

    def __init__(
        self,
        use_sim: bool = True,
        pin_left: int = ESC_PIN_LEFT,
        pin_right: int = ESC_PIN_RIGHT,
        hw_chan_left: int = HW_PWM_CHAN_LEFT,
        hw_chan_right: int = HW_PWM_CHAN_RIGHT,
        arming_seconds: float = 2.0,
        reverse_neutral_pause_s: float = 0.08,
        logger=None,
    ):
        self.use_sim = bool(use_sim)
        self.pin_left = int(pin_left)
        self.pin_right = int(pin_right)
        self.hw_chan_left = int(hw_chan_left)
        self.hw_chan_right = int(hw_chan_right)
        self.arming_seconds = max(0.0, float(arming_seconds))
        self.reverse_neutral_pause_s = max(0.0, float(reverse_neutral_pause_s))
        self._logger = logger

        self._lock = threading.Lock()
        self._lgpio_mod = None
        self._lgpio_handle = None
        self._closed = False
        self.backend = "sim"
        self.current_pulse_left = NEUTRAL_PULSE_US
        self.current_pulse_right = NEUTRAL_PULSE_US

        if self.use_sim:
            self._esc_left = _MockESC(self.pin_left)
            self._esc_right = _MockESC(self.pin_right)
            self.backend = "sim"
            self._log_info("BrushlessController inicializado en modo simulación.")
        else:
            self._init_hardware()

    def _log_info(self, msg: str) -> None:
        if self._logger is not None:
            self._logger.info(msg)

    def _log_warn(self, msg: str) -> None:
        if self._logger is not None:
            self._logger.warning(msg)

    def _init_hardware(self) -> None:
        hw_chip = _find_rp1_hardware_pwm_chip()
        if hw_chip is not None:
            try:
                self._esc_left = _SysfsHardwarePWMESC(hw_chip, self.hw_chan_left, self.pin_left)
                self._esc_right = _SysfsHardwarePWMESC(hw_chip, self.hw_chan_right, self.pin_right)
                self.backend = "hw_pwm"
                self._log_info(
                    f"PWM por hardware activado ({hw_chip}: GPIO {self.pin_left}=pwm{self.hw_chan_left}, "
                    f"GPIO {self.pin_right}=pwm{self.hw_chan_right})."
                )
                return
            except Exception as exc:
                self._log_warn(f"No se pudo inicializar PWM por hardware ({exc}); usando lgpio.tx_servo.")

        import lgpio as _lgpio  # Import diferido solo en Raspberry Pi

        self._lgpio_mod = _lgpio
        chip = 4 if os.path.exists("/dev/gpiochip4") else 0
        self._lgpio_handle = _lgpio.gpiochip_open(chip)
        self._esc_left = _LGPIOESC(self._lgpio_handle, self.pin_left, _lgpio)
        self._esc_right = _LGPIOESC(self._lgpio_handle, self.pin_right, _lgpio)
        self.backend = "lgpio"
        self._log_info(
            f"ESCs inicializados con lgpio.tx_servo en gpiochip{chip} "
            f"(GPIO {self.pin_left} y GPIO {self.pin_right})."
        )

    def arm(self) -> None:
        """Envía señal neutra (1500 µs) durante arming_seconds para armar ambos ESC."""
        with self._lock:
            self._esc_left.set_pulse_us(NEUTRAL_PULSE_US)
            self._esc_right.set_pulse_us(NEUTRAL_PULSE_US)
            self.current_pulse_left = NEUTRAL_PULSE_US
            self.current_pulse_right = NEUTRAL_PULSE_US

        if not self.use_sim and self.arming_seconds > 0.0:
            self._log_info(
                f"Armando ESCs en neutro ({NEUTRAL_PULSE_US} µs) durante {self.arming_seconds:.1f}s..."
            )
            sleep(self.arming_seconds)
            self._log_info("ESCs armados y listos.")
        else:
            self._log_info("ESCs armados (modo simulación).")

    def set_pulse_us(self, pulse_left_us: int, pulse_right_us: int, force: bool = False) -> Tuple[int, int]:
        """Aplica el ancho de pulso (1000..2000 µs) en ambos ESC con protección de reversa."""
        p_left = int(clamp(round(pulse_left_us), MIN_PULSE_US, MAX_PULSE_US))
        p_right = int(clamp(round(pulse_right_us), MIN_PULSE_US, MAX_PULSE_US))

        with self._lock:
            if self._closed:
                return NEUTRAL_PULSE_US, NEUTRAL_PULSE_US

            rev_left = _is_reversing(self.current_pulse_left, p_left)
            rev_right = _is_reversing(self.current_pulse_right, p_right)
            if (rev_left or rev_right) and self.reverse_neutral_pause_s > 0.0:
                if rev_left:
                    self._esc_left.set_pulse_us(NEUTRAL_PULSE_US)
                    self.current_pulse_left = NEUTRAL_PULSE_US
                if rev_right:
                    self._esc_right.set_pulse_us(NEUTRAL_PULSE_US)
                    self.current_pulse_right = NEUTRAL_PULSE_US
                if not self.use_sim:
                    sleep(self.reverse_neutral_pause_s)

            if force or p_left != self.current_pulse_left:
                self._esc_left.set_pulse_us(p_left)
                self.current_pulse_left = p_left
            if force or p_right != self.current_pulse_right:
                self._esc_right.set_pulse_us(p_right)
                self.current_pulse_right = p_right

            return self.current_pulse_left, self.current_pulse_right

    def stop(self) -> Tuple[int, int]:
        return self.set_pulse_us(NEUTRAL_PULSE_US, NEUTRAL_PULSE_US, force=True)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                self._esc_left.set_pulse_us(NEUTRAL_PULSE_US)
                self._esc_right.set_pulse_us(NEUTRAL_PULSE_US)
                self.current_pulse_left = NEUTRAL_PULSE_US
                self.current_pulse_right = NEUTRAL_PULSE_US
                if not self.use_sim:
                    sleep(0.1)
                self._esc_left.stop_pwm()
                self._esc_right.stop_pwm()
                if self._lgpio_mod is not None and self._lgpio_handle is not None:
                    self._lgpio_mod.gpio_free(self._lgpio_handle, self.pin_left)
                    self._lgpio_mod.gpio_free(self._lgpio_handle, self.pin_right)
                    self._lgpio_mod.gpiochip_close(self._lgpio_handle)
            except Exception:
                pass
