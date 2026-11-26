# NahumBotV2 - Software del Robot

Backend embarcado en **FastAPI** para controlar el robot desde una **Raspberry Pi** (probado en **Raspberry Pi 5** con **Raspberry Pi OS / Debian Trixie**). Gestiona propulsión con motores brushless (ESC bidireccionales), bombas de agua, sensores de calidad de agua vía Arduino, cámara y GPS.

---

## 1. Arquitectura del proyecto

```text
Cliente / Frontend (HTTP REST + WebSockets)
            │
            ▼
  src/server/main.py  (FastAPI, puerto 8050 + hilo motor_thread)
   ├── Movimiento ──► src/motor/brushless_movement.py (ESCs bidireccionales vía lgpio.tx_pulse)
   │              ├── src/motor/ball_follower.py      (modo "dog": seguimiento de pelota verde con OpenCV)
   │              └── src/server/map_mode.py          (cálculo Haversine de distancia y rumbo GPS)
   ├── Bombas     ──► src/waterbomb/waterbomb.py      (relés de llenado/vaciado vía gpiozero + lgpio)
   ├── GPS        ──► src/gps/arduino_gps.py          (lectura NMEA serial en /dev/ttyACM0)
   ├── Sensores   ──► src/arduino/main.py             (serial /dev/serial0 ↔ src/arduino/sensores.ino)
   ├── Cámara     ──► src/camera/main.py              (OpenCV VideoCapture(0) → JPEG base64)
   └── Config     ──► src/constants.py                (is_simulation_mode, is_cam_simulation_mode)
```

### Modos de movimiento (`PUT /change-mode`)
- **`control`**: control manual mediante `POST /control-robot` (`forward`, `backward`, `turn_left`, `turn_right`, `stop`).
- **`dog`**: seguimiento automático de objeto verde usando cámara (`ball_follower.py`).
- **`map`**: navegación autónoma hacia `target_coords` (`PUT /change-target`) usando distancia y rumbo GPS (`map_mode.py`).
- **`path`**: reservado en la API, pendiente de implementación.

---

## 2. Conexiones y Pinout (Raspberry Pi - Header de 40 pines)

### Motores Brushless (ESC bidireccionales)
Configurados en `src/motor/brushless_movement.py`:

| Componente | Variable | GPIO (BCM) | Pin físico | Notas |
| :--- | :--- | :---: | :---: | :--- |
| **Motor 1 (izquierdo)** | `ESC_PIN1` | **GPIO 18** | **Pin 12** | Canal PWM0 |
| **Motor 2 (derecho)** | `ESC_PIN2` | **GPIO 13** | **Pin 33** | Canal PWM1 |
| **Tierra común** | — | **GND** | **Pin 14 / Pin 34** (cualquier GND) | Obligatorio compartir GND con ambos ESC |

> **Importante:** Conecta únicamente los cables de **Señal** y **GND** de cada ESC a la Raspberry Pi. **No conectes el cable rojo (+5V BEC)** de los ESC a la Pi si esta ya tiene su propia alimentación.

### Otros periféricos

| Componente | Archivo | Interfaz / Pin | Pin físico |
| :--- | :--- | :--- | :---: |
| **Bomba de llenado** | `src/waterbomb/waterbomb.py` | **GPIO 23** (lógica activa en LOW) | **Pin 16** |
| **Bomba de vaciado** | `src/waterbomb/waterbomb.py` | **GPIO 24** (lógica activa en LOW) | **Pin 18** |
| **Arduino (sensores agua)** | `src/arduino/main.py` | Serial `/dev/serial0` (9600 baud) | Pines 8/10 |
| **GPS** | `src/gps/arduino_gps.py` | Serial `/dev/ttyACM0` (115200 baud) | USB |
| **Cámara** | `src/camera/main.py` | `/dev/video0` (`cv2.VideoCapture(0)`) | USB / CSI |

---

## 3. Instalación en Raspberry Pi OS (Debian Trixie / Pi 5)

En **Debian Trixie** y **Raspberry Pi 5** (chip RP1), las librerías antiguas `pigpio` (`pigpiod`) y `RPi.GPIO` quedaron obsoletas y ya no están en los repositorios oficiales. Este proyecto utiliza **`lgpio`** (y **`gpiozero`** sobre `lgpio`), que hablan directamente con `/dev/gpiochip*` sin necesidad de ningún demonio en segundo plano.

### Paso 1: Instalar dependencias del sistema
```bash
sudo apt update
sudo apt install -y python3-gpiozero python3-lgpio
```

Asegúrate de que tu usuario tenga permisos de acceso al GPIO:
```bash
sudo usermod -aG gpio $USER
# Cerrar sesión y volver a iniciar para aplicar el grupo
```

### Paso 2: Crear el entorno virtual e instalar paquetes Python
Usar `--system-site-packages` permite aprovechar `python3-lgpio` y `python3-gpiozero` del sistema sin compilarlos desde cero:

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

python -m pip install --editable .
pip install "uvicorn[standard]" opencv-python
```

*(Si prefieres instalar `lgpio` con `pip` en un entorno aislado sin `--system-site-packages`, instala primero `sudo apt install -y swig liblgpio-dev` y luego `pip install gpiozero lgpio`.)*

---

## 4. Cómo funciona el módulo de movimiento (ESCs bidireccionales)

### Por qué se usa `lgpio.tx_pulse()` en lugar de `gpiozero.AngularServo`
En `gpiozero`, `LGPIOPin._set_state` trunca el ciclo de trabajo a entero (`int(value * 100)`). A **50 Hz** (periodo de `20,000 µs`), eso redondea el pulso neutro de `1500 µs` (`7.5%`) a `7%` (`1400 µs`), impidiendo que los ESC bidireccionales armen correctamente y limitando el rango útil a solo 6 pasos.

Por eso `src/motor/brushless_movement.py` controla los ESC directamente con **`lgpio.tx_pulse()`**, logrando resolución exacta de **1 µs** (1000 pasos entre reversa y avance):

| Estado | Velocidad (`0–100`) | Pulso PWM (50 Hz / 20 ms) |
| :--- | :---: | :---: |
| **Reversa máxima** | `-100` (`backward(100)`) | **1000 µs** |
| **Neutro / Stop / Armado** | `0` (`stop()`) | **1500 µs** |
| **Avance máximo** | `+100` (`forward(100)`) | **2000 µs** |

- **Secuencia de armado:** al iniciar con hardware real, el módulo envía `1500 µs` a ambos ESC durante `2 segundos` (`ARMING_SECONDS = 2.0`) para que emitan los pitidos de armado y queden listos.
- **Limpieza segura:** al cerrar Python o detener el servidor (`Ctrl+C`), un manejador `atexit` y el evento `shutdown` de FastAPI devuelven ambos motores a neutro (`1500 µs`) y liberan los pines GPIO.
- **Anti-jitter:** solo se actualiza `tx_pulse` cuando el pulso objetivo cambia, evitando reescrituras repetidas innecesarias.

### Cómo se aplica la velocidad a los motores
El valor `movement_speed` (`0–100`) aplica de forma global a ambos motores según la acción:

- **`forward(speed)`**: ambos motores avanzan (`1500 + delta µs`).
- **`backward(speed)`**: ambos motores retroceden (`1500 - delta µs`).
- **`turn_left(speed)`**: izquierdo en neutro (`1500 µs`), derecho avanza (`1500 + delta µs`). Con `pivot=True`, el izquierdo va en reversa (`1500 - delta µs`) para girar sobre su eje.
- **`turn_right(speed)`**: izquierdo avanza (`1500 + delta µs`), derecho en neutro (`1500 µs`). Con `pivot=True`, el derecho va en reversa.
- **`stop()`**: ambos motores a `1500 µs`.
- **Control individual en Python:** `forward(speed_izq, speed_der)` y `backward(speed_izq, speed_der)` permiten mover cada motor de forma independiente (útil para probar un solo ESC o calibrar diferencias de empuje).

### Modo simulación vs. hardware real
En `src/constants.py`:
- `is_simulation_mode = False` → envía señales PWM reales a los pines GPIO (y controla bombas/Arduino).
- `is_simulation_mode = True` → usa mocks en memoria para probar el servidor sin hardware conectado.

---

## 5. Pruebas y ejecución

> **Seguridad:** Retira siempre las hélices antes de hacer pruebas en banco y empieza con velocidades bajas (`20`–`30`).

### A. Probar los motores directamente desde Python (sin servidor)

Prueba rápida (arma 2 s en neutro, avanza 3 s al 25% y se detiene):
```bash
PYTHONPATH=./src .venv/bin/python -c "
from time import sleep
from motor.brushless_movement import forward, stop
try:
    forward(25)
    sleep(3)
finally:
    stop()
"
```

Consola interactiva para probar cada función o motor individual:
```bash
PYTHONPATH=./src .venv/bin/python
```
```python
from motor.brushless_movement import forward, backward, turn_left, turn_right, stop

forward(30)                 # Ambos adelante (30%)
backward(30)                # Ambos en reversa (30%)
turn_left(30)               # Giro izquierda
turn_right(30)              # Giro derecha
turn_left(30, pivot=True)   # Giro sobre su eje
forward(30, 0)              # Solo motor izquierdo (GPIO 18)
forward(0, 30)              # Solo motor derecho (GPIO 13)
stop()                      # Neutro (1500 µs)
```

### B. Ejecutar el servidor FastAPI

En Linux / Raspberry Pi:
```bash
source .venv/bin/activate
PYTHONPATH=./src uvicorn server.main:app --host 0.0.0.0 --port 8050
```

En Windows (solo desarrollo/simulación):
```bash
fastapi dev src/server/main.py
```

Interfaz interactiva de pruebas (Swagger):
- Abrir en navegador: `http://<IP-DE-LA-RASPBERRY>:8050/docs`

### C. Probar endpoints con `curl`

```bash
# Cambiar modo a control manual ("control" | "dog" | "map")
curl -X PUT http://localhost:8050/change-mode \
  -H "Content-Type: application/json" \
  -d '{"movement_mode": "control"}'

# Ajustar velocidad global (0 a 100)
curl -X PUT http://localhost:8050/change-speed \
  -H "Content-Type: application/json" \
  -d '{"movement_speed": 30}'

# Mover ("forward" | "backward" | "turn_left" | "turn_right" | "stop")
curl -X POST http://localhost:8050/control-robot \
  -H "Content-Type: application/json" \
  -d '{"action": "forward"}'

# Detener
curl -X POST http://localhost:8050/control-robot \
  -H "Content-Type: application/json" \
  -d '{"action": "stop"}'

# Bombas de agua ("none" | "fill" | "empty")
curl -X PUT http://localhost:8050/change-water-bomb-mode \
  -H "Content-Type: application/json" \
  -d '{"mode": "none"}'
```

---

## 6. Diagnóstico y solución de problemas

1. **No sale ninguna señal PWM por los pines:**
   - Verifica que `is_simulation_mode = False` en `src/constants.py`.
   - Mientras corre la prueba, abre otra terminal y revisa el estado real de los pines:
     ```bash
     pinctrl get 18,13
     ```
     Ambos deben aparecer como `op` (output) alternando entre `hi` y `lo`.
   - Confirma que existe `/dev/gpiochip4` (en Pi 5) o `/dev/gpiochip0` y que tu usuario pertenece al grupo `gpio` (`id` o `groups`).

2. **El ESC pita constantemente o no arma:**
   - Verifica el **GND común** entre los ESC y la Raspberry Pi.
   - Algunos ESC requieren más tiempo en neutro (`ARMING_SECONDS = 3.0`) o un rango distinto de pulsos (ajusta `MIN_PULSE_US`, `NEUTRAL_PULSE_US`, `MAX_PULSE_US` en `src/motor/brushless_movement.py`).
   - Puedes probar pulsos manuales con `set_pulse_us(1500, 1500)` desde Python para verificar el punto exacto donde arma y arranca tu ESC.

3. **Un motor gira en sentido contrario al otro:**
   - Intercambia dos de los tres cables de fase entre el ESC y el motor brushless (o invierte el signo del pulso para ese canal en `brushless_movement.py`).

4. **Si notas jitter (vibración irregular) bajo carga de CPU:**
   - Los pines elegidos (**GPIO 18** y **GPIO 13**) coinciden con **PWM0** y **PWM1 por hardware** de la Raspberry Pi. Si en el futuro necesitas PWM 100% por hardware (cero jitter), se puede habilitar `dtoverlay=pwm-2chan` en `/boot/firmware/config.txt` y usar `/sys/class/pwm/pwmchip0` (por ejemplo con `rpi-hardware-pwm`).

5. **Arduino desconectado al probar solo motores:**
   - `src/arduino/main.py` ya no detiene el servidor si `/dev/serial0` no está disponible; solo muestra una advertencia y permite usar el resto de endpoints normalmente.

6. **Pendientes conocidos fuera del driver de motores:**
   - En `src/server/main.py`, el WebSocket `/current-location` tiene `new_orientation = 0` fijo (falta conectar la lectura real de brújula para navegación real en modo `map`).
   - El modo `path` aún no tiene lógica implementada.
