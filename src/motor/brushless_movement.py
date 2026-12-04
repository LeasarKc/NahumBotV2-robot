import atexit
import os
import threading
from time import sleep
from constants import disable_motors, is_simulation_mode

# Pines GPIO (numeración BCM) para los ESC bidireccionales
ESC_PIN1 = 18  # Motor izquierdo (Pin físico 12)
ESC_PIN2 = 13  # Motor derecho (Pin físico 33)

# Señal PWM estándar de 50 Hz (periodo 20,000 µs) para ESC RC bidireccionales:
# 1000 µs = reversa máxima | 1500 µs = neutro/stop | 2000 µs = avance máximo
FRAME_PERIOD_US = 20000
MIN_PULSE_US = 1000
NEUTRAL_PULSE_US = 1500
MAX_PULSE_US = 2000
PULSE_SPAN_US = 500  # ±500 µs desde neutro (1000..2000 µs)

DEFAULT_SPEED = 55.0
ARMING_SECONDS = 2.0

# Parámetros de rampa suave (aceleración y desaceleración gradual)
# A 25 Hz (tick cada 40ms):
# - 18 µs/tick ≈ 450 µs/s -> de 0% a 90% (+450 µs) tarda ~1.0s
# - 22 µs/tick ≈ 550 µs/s -> de 90% a 0% (-450 µs) tarda ~0.8s
RAMP_TICK_SECONDS = float(os.getenv("MOTOR_RAMP_TICK_S", "0.04"))
RAMP_STEP_UP_US = max(1, int(os.getenv("MOTOR_RAMP_STEP_UP_US", "18")))
RAMP_STEP_DOWN_US = max(1, int(os.getenv("MOTOR_RAMP_STEP_DOWN_US", "22")))


class _MockESC:
    def __init__(self, pin):
        self.pin = pin
        self.pulse_us = NEUTRAL_PULSE_US

    def set_pulse_us(self, pulse_us):
        self.pulse_us = int(pulse_us)

    def close(self):
        pass


class _LGPIOESC:
    """Controlador de ESC con precisión de microsegundos usando lgpio.tx_pulse."""

    def __init__(self, handle, pin, lgpio_mod):
        self._handle = handle
        self.pin = pin
        self._lgpio = lgpio_mod
        self.pulse_us = NEUTRAL_PULSE_US
        self._lgpio.gpio_claim_output(self._handle, self.pin, 0)
        self.set_pulse_us(NEUTRAL_PULSE_US)

    def set_pulse_us(self, pulse_us):
        pulse_us = max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse_us))))
        off_us = FRAME_PERIOD_US - pulse_us
        self._lgpio.tx_pulse(self._handle, self.pin, pulse_us, off_us, 0, 0)
        self.pulse_us = pulse_us

    def stop_pwm(self):
        self._lgpio.tx_pulse(self._handle, self.pin, 0, 0, 0, 0)


_lgpio_handle = None
_lgpio_mod = None
_esc_lock = threading.Lock()
_ramp_stop_event = threading.Event()

_current_pulse_1 = NEUTRAL_PULSE_US
_current_pulse_2 = NEUTRAL_PULSE_US
_target_pulse_1 = NEUTRAL_PULSE_US
_target_pulse_2 = NEUTRAL_PULSE_US

if is_simulation_mode or disable_motors:
    esc1 = _MockESC(ESC_PIN1)
    esc2 = _MockESC(ESC_PIN2)
    if disable_motors:
        print("Módulo de motores desactivado (--no-motors): ESCs en modo mock (no se inicializan pines GPIO).")
    else:
        print("Modo simulación activado: ESC brushless simulados (no se inicializan pines GPIO).")
else:
    import lgpio as _lgpio

    _lgpio_mod = _lgpio
    chip = 4 if os.path.exists("/dev/gpiochip4") else 0
    _lgpio_handle = _lgpio.gpiochip_open(chip)

    esc1 = _LGPIOESC(_lgpio_handle, ESC_PIN1, _lgpio)
    esc2 = _LGPIOESC(_lgpio_handle, ESC_PIN2, _lgpio)

    def _cleanup():
        try:
            _ramp_stop_event.set()
            esc1.set_pulse_us(NEUTRAL_PULSE_US)
            esc2.set_pulse_us(NEUTRAL_PULSE_US)
            sleep(0.1)
            esc1.stop_pwm()
            esc2.stop_pwm()
            _lgpio_mod.gpio_free(_lgpio_handle, ESC_PIN1)
            _lgpio_mod.gpio_free(_lgpio_handle, ESC_PIN2)
            _lgpio_mod.gpiochip_close(_lgpio_handle)
        except Exception:
            pass

    atexit.register(_cleanup)

    print(
        f"Armando ESCs bidireccionales en neutro ({NEUTRAL_PULSE_US} µs) "
        f"en GPIO {ESC_PIN1} y {ESC_PIN2} (gpiochip{chip}) durante {ARMING_SECONDS}s..."
    )
    sleep(ARMING_SECONDS)
    print("ESCs armados y listos.")


def _clamp_pulse(pulse_us):
    return max(MIN_PULSE_US, min(MAX_PULSE_US, int(round(pulse_us))))


def _pulse_to_signed_speed(pulse_us):
    """Convierte un pulso (1000..2000 µs) a velocidad con signo (-100..100%)."""
    return round(((float(pulse_us) - NEUTRAL_PULSE_US) / PULSE_SPAN_US) * 100.0, 1)


def _step_pulse_towards(current_us, target_us):
    """Avanza un pulso gradualmente hacia el objetivo con distinta tasa al subir o bajar."""
    if current_us == target_us:
        return current_us

    # Si cambia de sentido (ej. avance -> reversa), bajar primero pasando por neutro (1500 µs)
    if (current_us > NEUTRAL_PULSE_US and target_us < NEUTRAL_PULSE_US) or (
        current_us < NEUTRAL_PULSE_US and target_us > NEUTRAL_PULSE_US
    ):
        step = RAMP_STEP_DOWN_US
        if current_us > NEUTRAL_PULSE_US:
            return max(NEUTRAL_PULSE_US, current_us - step)
        return min(NEUTRAL_PULSE_US, current_us + step)

    current_mag = abs(current_us - NEUTRAL_PULSE_US)
    target_mag = abs(target_us - NEUTRAL_PULSE_US)
    step = RAMP_STEP_UP_US if target_mag > current_mag else RAMP_STEP_DOWN_US

    diff = target_us - current_us
    if abs(diff) <= step:
        return target_us
    return current_us + (step if diff > 0 else -step)


def _apply_hardware_pulses_unlocked(p1, p2, force=False):
    global _current_pulse_1, _current_pulse_2
    if force or p1 != _current_pulse_1:
        esc1.set_pulse_us(p1)
        _current_pulse_1 = p1
    if force or p2 != _current_pulse_2:
        esc2.set_pulse_us(p2)
        _current_pulse_2 = p2


def _ramp_worker():
    while not _ramp_stop_event.is_set():
        with _esc_lock:
            next_p1 = _step_pulse_towards(_current_pulse_1, _target_pulse_1)
            next_p2 = _step_pulse_towards(_current_pulse_2, _target_pulse_2)
            if next_p1 != _current_pulse_1 or next_p2 != _current_pulse_2:
                _apply_hardware_pulses_unlocked(next_p1, next_p2)
        _ramp_stop_event.wait(RAMP_TICK_SECONDS)


_ramp_thread = threading.Thread(
    target=_ramp_worker,
    name="esc-ramp-worker",
    daemon=True,
)
_ramp_thread.start()


def _speed_to_delta_us(speed):
    """Convierte una velocidad de 0..100 a un desplazamiento de 0..500 µs."""
    clamped = max(0.0, min(100.0, float(speed)))
    return int(round((clamped / 100.0) * PULSE_SPAN_US))


def get_motor_state():
    """Retorna el estado actual y objetivo de ambos motores para telemetría."""
    with _esc_lock:
        c1, c2 = _current_pulse_1, _current_pulse_2
        t1, t2 = _target_pulse_1, _target_pulse_2

    return {
        "left_pulse_us": c1,
        "right_pulse_us": c2,
        "target_left_pulse_us": t1,
        "target_right_pulse_us": t2,
        "left_speed": _pulse_to_signed_speed(c1),
        "right_speed": _pulse_to_signed_speed(c2),
        "target_left_speed": _pulse_to_signed_speed(t1),
        "target_right_speed": _pulse_to_signed_speed(t2),
        "ramping": (c1 != t1) or (c2 != t2),
    }


def set_pulse_us(pulse1_us, pulse2_us, force=False, immediate=False):
    """Establece el ancho de pulso objetivo (1000..2000 µs) con rampa suave por defecto."""
    global _target_pulse_1, _target_pulse_2

    p1 = _clamp_pulse(pulse1_us)
    p2 = _clamp_pulse(pulse2_us)

    with _esc_lock:
        _target_pulse_1 = p1
        _target_pulse_2 = p2
        if immediate:
            _apply_hardware_pulses_unlocked(p1, p2, force=force)


def forward(speed_a=DEFAULT_SPEED, speed_b=None):
    if speed_b is None:
        speed_b = speed_a
    p1 = NEUTRAL_PULSE_US + _speed_to_delta_us(speed_a)
    p2 = NEUTRAL_PULSE_US + _speed_to_delta_us(speed_b)
    set_pulse_us(p1, p2)
    print(f"Avanzando (rampa suave) - objetivo PWM ESC: izq={p1} µs, der={p2} µs")


def backward(speed_a=DEFAULT_SPEED, speed_b=None):
    if speed_b is None:
        speed_b = speed_a
    p1 = NEUTRAL_PULSE_US - _speed_to_delta_us(speed_a)
    p2 = NEUTRAL_PULSE_US - _speed_to_delta_us(speed_b)
    set_pulse_us(p1, p2)
    print(f"Retrocediendo (rampa suave) - objetivo PWM ESC: izq={p1} µs, der={p2} µs")


def stop(immediate=False):
    set_pulse_us(NEUTRAL_PULSE_US, NEUTRAL_PULSE_US, force=immediate, immediate=immediate)
    mode_label = "inmediato" if immediate else "rampa suave"
    print(
        f"STOP EN BRUSHLESS MOVEMENT ({mode_label} -> objetivo PWM ESC: "
        f"{NEUTRAL_PULSE_US} µs, {NEUTRAL_PULSE_US} µs)"
    )


def turn_left(speed=DEFAULT_SPEED, pivot=False):
    delta = _speed_to_delta_us(speed)
    p_right = NEUTRAL_PULSE_US + delta
    p_left = NEUTRAL_PULSE_US - delta if pivot else NEUTRAL_PULSE_US
    set_pulse_us(p_left, p_right)
    print(f"Girando a la izquierda (rampa suave) - objetivo PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_right(speed=DEFAULT_SPEED, pivot=False):
    delta = _speed_to_delta_us(speed)
    p_left = NEUTRAL_PULSE_US + delta
    p_right = NEUTRAL_PULSE_US - delta if pivot else NEUTRAL_PULSE_US
    set_pulse_us(p_left, p_right)
    print(f"Girando a la derecha (rampa suave) - objetivo PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_left_dog(speed=DEFAULT_SPEED):
    p_right = NEUTRAL_PULSE_US + _speed_to_delta_us(speed)
    p_left = NEUTRAL_PULSE_US + _speed_to_delta_us(speed * 0.5)
    set_pulse_us(p_left, p_right)
    print(f"Girando izquierda (dog, rampa suave) - objetivo PWM ESC: izq={p_left} µs, der={p_right} µs")


def turn_right_dog(speed=DEFAULT_SPEED):
    p_left = NEUTRAL_PULSE_US + _speed_to_delta_us(speed)
    p_right = NEUTRAL_PULSE_US + _speed_to_delta_us(speed * 0.5)
    set_pulse_us(p_left, p_right)
    print(f"Girando derecha (dog, rampa suave) - objetivo PWM ESC: izq={p_left} µs, der={p_right} µs")
