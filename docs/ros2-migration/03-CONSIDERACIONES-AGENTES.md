# Consideraciones Críticas para Agentes IA y Desarrolladores

Lee este archivo **antes** de crear, editar o refactorizar cualquier código de la migración a ROS 2.

---

## 1. Entorno de Desarrollo (PC Windows) vs Ejecución (Raspberry Pi 5 + Docker)

Este repositorio se edita normalmente en un **PC Windows sin ROS 2 instalado nativamente**, mientras que la compilación y ejecución real ocurren en una **Raspberry Pi 5 dentro de un contenedor Docker con ROS 2**.

### Reglas obligatorias por esta separación:
1. **Fin de línea siempre LF (`\n`), NUNCA CRLF (`\r\n`):**
   - Especialmente en scripts `.sh`, `Dockerfile`, `docker-compose.yml`, archivos Python con shebang (`#!/usr/bin/env python3`) y archivos de configuración.
   - Si no existe, mantener un `.gitattributes` forzando `eol=lf` para `*.py`, `*.sh`, `*.launch.py`, `*.yaml`, `*.xml`, `*.msg`, `*.srv`, `*.action`, `Dockerfile`.
2. **No asumir `rclpy` ni librerías de Raspberry Pi en el PC:**
   - Nunca ejecutar `colcon build` ni importar `lgpio`/`picamera2` esperando que funcionen en Windows.
   - Si se escriben pruebas unitarias para ejecutar en el PC, deben probar lógica pura (mezcla diferencial, parsers NMEA, cálculos Haversine, máquina de estados) desacoplada de `rclpy` y del hardware.
3. **Imports perezosos (lazy imports) para hardware:**
   - `lgpio`, `gpiozero`, `picamera2`, `libcamera`, `smbus2` deben importarse únicamente cuando `use_sim == False`, nunca al nivel superior del módulo.
4. **Todo nodo hardware DEBE soportar `use_sim:=true`:**
   - Permite probar la arquitectura ROS 2 completa (incluso en Docker en PC o en la Pi sin periféricos conectados) antes de tocar hardware real.
5. **Estado de verificación honesto en el plan:**
   - Si un agente implementa código desde el PC sin poder ejecutarlo en la Pi 5, debe dejar claro en `01-PLAN-IMPLEMENTACION.md` qué tareas tienen el código escrito y cuáles requieren validación física en la Raspberry Pi 5.

---

## 2. No Romper el Sistema Actual (`src/`) Durante la Migración

- El código legacy en `src/` **sigue siendo el sistema operativo actual del barco** hasta que cada fase de ROS 2 sea probada en agua/banco.
- **No borrar ni romper** `src/server/main.py` ni los drivers en `src/` mientras la Fase 1 y Fase 2 no estén validadas en la Pi 5.
- Todo el código ROS 2 nuevo debe vivir en `ros2_ws/src/`. Puedes copiar o adaptar la lógica probada de `src/` hacia los paquetes ROS 2, refactorizándola para eliminar estado global y efectos secundarios al importar.

---

## 3. Restricciones Reales de Hardware (NahumBotV2 / Raspberry Pi 5)

Cualquier agente que toque propulsión, cámara, GPS o GPIO debe respetar estos hechos verificados en el código actual:

### Motores Brushless (ESCs bidireccionales)
- **Pines (BCM):**
  - Motor izquierdo: **GPIO 18** (Pin físico 12, RP1 PWM0 canal 2).
  - Motor derecho: **GPIO 13** (Pin físico 33, RP1 PWM0 canal 1).
- **Backend PWM:** Preferir `/sys/class/pwm/pwmchip*` (chip RP1 `1f00098000.pwm`, cero jitter, requiere `dtoverlay=pwm-2chan,pin=18,func=2,pin2=13,func2=4` en el host) con fallback a `lgpio.tx_servo`. **No usar `pigpio`, `RPi.GPIO` ni `gpiozero.AngularServo`** (no funcionan en Pi 5 / Trixie o truncan el pulso neutro de `1500 µs`).
- **Rango de pulsos (50 Hz / periodo 20,000 µs):**
  - `1000 µs` = reversa máxima | `1500 µs` = neutro/stop | `2000 µs` = avance máximo.
- **Secuencia de armado obligatoria:** mantener `1500 µs` por `2.0 s` al iniciar.
- **Protección de reversa:** al invertir sentido de golpe (pasar de `>1500` a `<1500` o viceversa), hacer una breve pausa en `1500 µs` (`~0.08 s`) para no disparar freno/desincronización del ESC.
- **Seguridad crítica:**
  - `propulsion_node` **debe** implementar un watchdog (`0.5–1.0 s`) que ponga ambos motores en `1500 µs` si deja de llegar `/cmd_vel`.
  - Al cerrar el nodo (`SIGINT`/`SIGTERM`), siempre enviar `1500 µs` antes de deshabilitar PWM.
  - Recordar siempre al usuario **retirar las hélices** antes de pruebas en banco.

### Cámara
- Soporta **Picamera2 (CSI)** con volteo por hardware (`Transform`) y control de enfoque (`AfMode` / `LensPosition`), con fallback a **OpenCV `VideoCapture` (USB)**.
- En Docker sobre Pi 5, Picamera2/libcamera suele requerir pasar `/dev/video*`, `/dev/media*`, `/dev/dma_heap` y librerías compatibles, o bien usar una cámara USB (`/dev/video0`). Verificar en la Pi qué cámara está montada antes de asumir CSI vs USB.
- Publicar en `CompressedImage` (JPEG) para el streaming al frontend y evitar re-comprimir múltiples veces.

### GPS y Brújula
- Soporta **`gpsd`** (`127.0.0.1:2947`, TCP JSON) y lectura **serial NMEA directa** (`/dev/ttyACM0`, `115200` baud).
- **Pendiente conocido del proyecto:** El rumbo (`orientation`) basado solo en `track` del GPS únicamente es válido cuando el barco se desplaza con velocidad; quieto o girando lento es ruidoso. No asumir precisión de rumbo fino hasta integrar la IMU/brújula en Fase 5.

### Legado de Calidad de Agua (Opcional)
- Bombas de agua: GPIO 23 (llenado) y GPIO 24 (vaciado), **lógica activa en LOW** (inicializar siempre en `HIGH` para que arranquen apagadas).
- Arduino de sensores: `/dev/serial0` a `9600` baud.

---

## 4. Consideraciones de Docker en Raspberry Pi 5

Al escribir o modificar `Dockerfile` / `docker-compose.yml` para la Pi 5:
- Usar **`network_mode: host`** (evita problemas de descubrimiento DDS de ROS 2 y permite conectarse al `gpsd` del host en `127.0.0.1:2947`).
- Configurar `ROS_DOMAIN_ID` de forma consistente (ej. `ROS_DOMAIN_ID=42`).
- Mapear dispositivos necesarios (usar `devices` o `privileged: true` en fase de pruebas de hardware, y volúmenes como `/sys/class/pwm:/sys/class/pwm`).
- Mantener la arquitectura objetivo en mente: **ARM64 (`linux/arm64`)** en la Raspberry Pi 5.

---

## 5. Buenas Prácticas ROS 2 para los Nodos del Proyecto

1. **Un nodo, una responsabilidad:** nunca mezclar captura de cámara, inferencia IA y control de motores en el mismo nodo.
2. **Parámetros ROS en lugar de variables de entorno/globales:** todo lo configurable (`use_sim`, pines, puertos seriales, umbrales, velocidades máximas) debe declararse con `declare_parameter()` y cargarse desde archivos YAML en `nahumbot_bringup/config/`.
3. **Callbacks no bloqueantes:** evitar `time.sleep()` largos dentro de callbacks de ROS 2 (como el `sleep(6)` que tenía `mapStep` en el código legacy). Usar `create_timer()` y `MultiThreadedExecutor` cuando sea necesario.
4. **QoS adecuado:**
   - Sensores de alta frecuencia (cámara, LiDAR, IMU): `SensorDataQoS` (`BEST_EFFORT`, `KEEP_LAST(1-5)`).
   - Comandos de velocidad (`/cmd_vel`): `KEEP_LAST(1)` para no acumular comandos viejos.
   - Estados de misión / configuración: `RELIABLE` (y `TRANSIENT_LOCAL` si un nodo nuevo necesita leer el último estado al conectarse).
5. **Actualizar el plan al terminar:** al concluir cualquier cambio, actualizar los checkboxes `[x]` y la tabla de decisiones en `01-PLAN-IMPLEMENTACION.md`.
