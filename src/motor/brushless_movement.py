import atexit
import glob
import os
from time import sleep
from constants import disable_motors, is_simulation_mode

# Pines GPIO (numeración BCM) para los ESC bidireccionales
ESC_PIN1 = 18  # Motor izquierdo (Pin físico 12, RP1 PWM0 canal 2)
ESC_PIN2 = 13  # Motor derecho (Pin físico 33, RP1 PWM0 canal 1)

# Mapeo de canales PWM por hardware en Raspberry Pi 5 (RP1 1f00098000.pwm)
# Requiere en /boot/firmware/config.txt: dtoverlay=pwm-2chan,pin=18,func=2,pin2=13,func2=4
HW_PWM_CHAN_LEFT = 2   # GPIO 18 -> PWM0_CHAN2
HW_PWM_CHAN_RIGHT = 1  # GPIO 13 -> PWM0_CHAN1

# Señal PWM estándar de 50 Hz (periodo 20,000 µs) para ESC RC bidireccionales:
# 1000 µs = reversa máxima | 1500 µs = neutro/stop | 2000 µs = avance máximo
FRAME_PERIOD_US = 20000
FRAME_PERIOD_NS = FRAME_PERIOD_US * 1000
SERVO_FREQ_HZ = 50
MIN_PULSE_US = 1000
NEUTRAL_PULSE_US = 1500
MAX_PULSE_US = 2000
PULSE_SPAN_US = 500  # ±500 µs desde neutro (1000..2000 µs)

DEFAULT_SPEED = 55.0
ARMING_SECONDS = 2.0
REVERSE_NEUTRAL_PAUSE_S = float(os.getenv("MOTOR_REVERSE_PAUSE_S", "0.08"))


class _MockESC:
    def __init__(self, pin):
        self.pin = pin
        self.pulse_us = NEUTRAL_PULSE_US

    def set_pulse_us(self, pulse_us):
        self.pulse_us = int(pulse_us)

    def stop_pwm(self):
        pass


class _SysfsHardwarePWMESC:
    """Controlador de ESC por PWM hardware en Raspberry Pi 5 (/sys/class/pwm, cero jitter)."""

    def __init__(self, chip_path, channel, pin):
        self._chip_path = chip_path
        self._channel = channel
        self.pin = pin
        self._pwm_path = os.path.join(chip_path, f"pwm{channel}")
        self.pulse_us = NEUTRAL_PULSE_US

        if not os.path.exists(self._pwm_path):
            with open(os.path.join(chip_path, "export"), "w", encoding="utf-8") as f:
                f.write(str(channel))

        # Esperar a que sysfs cree los archivos Y udev aplique permisos de escritura al grupo gpio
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

    def _write(self, filename, value):
        with open(os.path.join(self._pwm_path, filename), "w", encoding="utf-8") as f:
            f.write(value)

    def set_pulse_us(self, pulse_us):
        pulse_us = max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse_us))))
        self._write("duty_cycle", str(pulse_us * 1000))
        self.pulse_us = pulse_us

    def stop_pwm(self):
        try:
            self._write("duty_cycle", str(NEUTRAL_PULSE_US * 1000))
            sleep(0.05)
            self._write("enable", "0")
        except Exception:
            pass


class _LGPIOESC:
    """Controlador de ESC con lgpio.tx_servo a 50 Hz."""

    def __init__(self, handle, pin, lgpio_mod):
        self._handle = handle
        self.pin = pin
        self._lgpio = lgpio_mod
        self.pulse_us = NEUTRAL_PULSE_US
        self._lgpio.gpio_claim_output(self._handle, self.pin, 0)
        self.set_pulse_us(NEUTRAL_PULSE_US)

    def set_pulse_us(self, pulse_us):
        pulse_us = max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse_us))))
        self._lgpio.tx_servo(self._handle, self.pin, pulse_us, SERVO_FREQ_HZ, 0, 0)
        self.pulse_us = pulse_us

    def stop_pwm(self):
        self._lgpio.tx_servo(self._handle, self.pin, 0, SERVO_FREQ_HZ, 0, 0)


def _find_rp1_hardware_pwm_chip():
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


_lgpio_handle = None
_lgpio_mod = None
_using_hardware_pwm = False

if is_simulation_mode or disable_motors:
    esc1 = _MockESC(ESC_PIN1)
    esc2 = _MockESC(ESC_PIN2)
    if disable_motors:
        print("Módulo de motores desactivado (--no-motors): ESCs en modo mock (no se inicializan pines GPIO).")
    else:
        print("Modo simulación activado: ESC brushless simulados (no se inicializan pines GPIO).")
else:
    hw_chip = _find_rp1_hardware_pwm_chip()
    if hw_chip is not None:
        try:
            esc1 = _SysfsHardwarePWMESC(hw_chip, HW_PWM_CHAN_LEFT, ESC_PIN1)
            esc2 = _SysfsHardwarePWMESC(hw_chip, HW_PWM_CHAN_RIGHT, ESC_PIN2)
            _using_hardware_pwm = True
            print(
                f"PWM por hardware activado ({hw_chip}: GPIO {ESC_PIN1}=pwm{HW_PWM_CHAN_LEFT}, "
                f"GPIO {ESC_PIN2}=pwm{HW_PWM_CHAN_RIGHT})."
            )
        except Exception as e:
            print(f"No se pudo inicializar PWM por hardware ({e}); usando lgpio.tx_servo.")
            _using_hardware_pwm = False

    if not _using_hardware_pwm:
        import lgpio as _lgpio

        _lgpio_mod = _lgpio
        chip = 4 if os.path.exists("/dev/gpiochip4") else 0
        _lgpio_handle = _lgpio.gpiochip_open(chip)

        esc1 = _LGPIOESC(_lgpio_handle, ESC_PIN1, _lgpio)
        esc2 = _LGPIOESC(_lgpio_handle, ESC_PIN2, _lgpio)

    def _cleanup():
        try:
            esc1.set_pulse_us(NEUTRAL_PULSE_US)
            esc2.set_pulse_us(NEUTRAL_PULSE_US)
            sleep(0.1)
            esc1.stop_pwm()
            esc2.stop_pwm()
            if _lgpio_mod is not None and _lgpio_handle is not None:
                _lgpio_mod.gpio_free(_lgpio_handle, ESC_PIN1)
                _lgpio_mod.gpio_free(_lgpio_handle, ESC_PIN2)
                _lgpio_mod.gpiochip_close(_lgpio_handle)
        except Exception:
            pass

    atexit.register(_cleanup)

    backend_label = "PWM hardware" if _using_hardware_pwm else "lgpio.tx_servo"
    print(
        f"Armando ESCs bidireccionales en neutro ({NEUTRAL_PULSE_US} µs) "
        f"en GPIO {ESC_PIN1} y {ESC_PIN2} ({backend_label}) durante {ARMING_SECONDS}s..."
    )
    sleep(ARMING_SECONDS)
    print("ESCs armados y listos.")

_current_pulse_1 = NEUTRAL_PULSE_US
_current_pulse_2 = NEUTRAL_PULSE_US


def _is_reversing(current_us, target_us):
    return (current_us > NEUTRAL_PULSE_US and target_us < NEUTRAL_PULSE_US) or (
        current_us < NEUTRAL_PULSE_US and target_us > NEUTRAL_PULSE_US
    )


def _speed_to_delta_us(speed):
    """Convierte una velocidad de 0..100 a un desplazamiento de 0..500 µs."""
    clamped = max(0.0, min(100.0, float(speed)))
    return int(round((clamped / 100.0) * PULSE_SPAN_US))


def set_pulse_us(pulse1_us, pulse2_us, force=False):
    """Establece el ancho de pulso exacto (1000..2000 µs) en ambos ESC."""
    global _current_pulse_1, _current_pulse_2

    p1 = max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse1_us))))
    p2 = max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse2_us))))

    # Si algún motor invierte el sentido de golpe, pasar brevemente por neutro (1500 µs)
    # para evitar que el ESC bidireccional active freno brusco o se desincronice
    rev1 = _is_reversing(_current_pulse_1, p1)
    rev2 = _is_reversing(_current_pulse_2, p2)
    if (rev1 or rev2) and REVERSE_NEUTRAL_PAUSE_S > 0:
        if rev1:
            esc1.set_pulse_us(NEUTRAL_PULSE_US)
            _current_pulse_1 = NEUTRAL_PULSE_US
        if rev2:
            esc2.set_pulse_us(NEUTRAL_PULSE_US)
            _current_pulse_2 = NEUTRAL_PULSE_US
        sleep(REVERSE_NEUTRAL_PAUSE_S)

    if force or p1 != _current_pulse_1:
        esc1.set_pulse_us(p1)
        _current_pulse_1 = p1
    if force or p2 != _current_pulse_2:
        esc2.set_pulse_us(p2)
        _current_pulse_2 = p2


def forward(speed_a=DEFAULT_SPEED, speed_b=None):
    if speed_b is None:
        speed_b = speed_a
    p1 = NEUTRAL_PULSE_US + _speed_to_delta_us(speed_a)
    p2 = NEUTRAL_PULSE_US + _speed_to_delta_us(speed_b)
    set_pulse_us(p1, p2)
    print(f"Avanzando - PWM ESC: izq={p1} µs, der={p2} µs")


def backward(speed_a=DEFAULT_SPEED, speed_b=None):
    if speed_b is None:
        speed_b = speed_a
    p1 = NEUTRAL_PULSE_US - _speed_to_delta_us(speed_a)
    p2 = NEUTRAL_PULSE_US - _speed_to_delta_us(speed_b)
    set_pulse_us(p1, p2)
    print(f"Retrocediendo - PWM ESC: izq={p1} µs, der={p2} µs")


def stop():
    set_pulse_us(NEUTRAL_PULSE_US, NEUTRAL_PULSE_US, force=True)
    print(f"STOP EN BRUSHLESS MOVEMENT (PWM ESC: {NEUTRAL_PULSE_US} µs, {NEUTRAL_PULSE_US} µs)")


def turn_left(speed=DEFAULT_SPEED, pivot=False):
    delta = _speed_to_delta_us(speed)
    p_right = NEUTRAL_PULSE_US + delta
    p_left = NEUTRAL_PULSE_US - delta if pivot else NEUTRAL_PULSE_US
    set_pulse_us(p_left, p_right)
    print(f"Girando a la izquierda - PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_right(speed=DEFAULT_SPEED, pivot=False):
    delta = _speed_to_delta_us(speed)
    p_left = NEUTRAL_PULSE_US + delta
    p_right = NEUTRAL_PULSE_US - delta if pivot else NEUTRAL_PULSE_US
    set_pulse_us(p_left, p_right)
    print(f"Girando a la derecha - PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_left_dog(speed=DEFAULT_SPEED):
    p_right = NEUTRAL_PULSE_US + _speed_to_delta_us(speed)
    p_left = NEUTRAL_PULSE_US + _speed_to_delta_us(speed * 0.5)
    set_pulse_us(p_left, p_right)
    print(f"Girando izquierda (dog) - PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_right_dog(speed=DEFAULT_SPEED):
    p_left = NEUTRAL_PULSE_US + _speed_to_delta_us(speed)
    p_right = NEUTRAL_PULSE_US + _speed_to_delta_us(speed * 0.5)
    set_pulse_us(p_left, p_right)
    print(f"Girando derecha (dog) - PWM ESC: izq={p_left} µs, der={p_right} µs")
