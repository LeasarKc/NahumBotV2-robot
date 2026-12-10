# Consideraciones Críticas para Agentes IA y Desarrolladores

Lee este archivo **antes** de crear, editar o refactorizar cualquier código de la migración a ROS 2.

---

## 1. Entorno de Desarrollo (PC Windows) vs Ejecución (Raspberry Pi 5 + Docker)

Este repositorio se edita normalmente en un **PC Windows sin ROS 2 instalado nativamente**, mientras que la compilación y ejecución real ocurren en una **Raspberry Pi 5 dentro de un contenedor Docker con ROS 2**.

### Reglas obligatorias por esta separación:
1. **Fin de línea siempre LF (`\n`), NUNCA CRLF (`\r\n`):**
   - Especialmente en scripts `.sh`, `Dockerfile`, `docker-compose.yml`, archivos Python con shebang (`#!/usr/bin/env python3`) y configuraciones YAML/XML.
   - Mantener `.gitattributes` forzando `eol=lf` para `*.py`, `*.sh`, `*.launch.py`, `*.yaml`, `*.xml`, `*.msg`, `*.srv`, `*.action`, `Dockerfile`.
2. **No asumir `rclpy` ni librerías de Raspberry Pi en el PC:**
   - Nunca ejecutar `colcon build` ni importar `lgpio`/`picamera2`/`smbus2` esperando que funcionen en Windows.
   - Las pruebas unitarias ejecutables en PC deben probar lógica pura (mezcla diferencial, parsers NMEA, Haversine, máquina de estados) desacoplada de `rclpy` y hardware.
3. **Imports perezosos (lazy imports) para hardware:**
   - `lgpio`, `gpiozero`, `picamera2`, `libcamera`, `smbus2` deben importarse únicamente cuando `use_sim == False`, nunca al nivel superior del módulo.
4. **Todo nodo hardware DEBE soportar `use_sim:=true`:**
   - Permite probar la arquitectura ROS 2 completa (incluso sin hardware conectado) antes de probar en la Pi 5.
5. **Estado de verificación honesto en el plan:**
   - Si un agente implementa código desde el PC sin poder ejecutarlo en la Pi 5, debe indicarlo claramente en `01-PLAN-IMPLEMENTACION.md` hasta validarlo físicamente en la Pi.

---

## 2. Alcance del Proyecto y Código Legacy (`src/`)

- **Enfoque exclusivo en recolección de basura plástica (botellas):** los sensores de calidad de agua (`src/arduino/`) y las bombas de agua (`src/waterbomb/`) quedan **descartados** de ROS 2. No crear nodos ni endpoints ROS 2 para ellos.
- **No romper `src/` durante la migración:** el servidor FastAPI legacy en `src/` sigue funcionando como respaldo hasta validar las fases equivalentes en ROS 2. Todo lo nuevo vive en `ros2_ws/src/`.

---

## 3. Restricciones Reales de Hardware (NahumBotV2 / Raspberry Pi 5)

### Motores Brushless (ESCs bidireccionales)
- **Pines (BCM):**
  - Motor izquierdo: **GPIO 18** (Pin físico 12, RP1 PWM0 canal 2).
  - Motor derecho: **GPIO 13** (Pin físico 33, RP1 PWM0 canal 1).
- **Backend PWM:** Preferir `/sys/class/pwm/pwmchip*` (chip RP1 `1f00098000.pwm`, cero jitter, requiere `dtoverlay=pwm-2chan,pin=18,func=2,pin2=13,func2=4` en el host) con fallback a `lgpio.tx_servo`. **No usar `pigpio`, `RPi.GPIO` ni `gpiozero.AngularServo`**.
- **Rango de pulsos (50 Hz / periodo 20,000 µs):**
  - `1000 µs` = reversa máxima | `1500 µs` = neutro/stop | `2000 µs` = avance máximo.
- **Armado y reversa:** mantener `1500 µs` durante `2.0 s` al iniciar; al invertir sentido bruscamente, hacer pausa breve (`~0.08 s`) en `1500 µs`.
- **Seguridad crítica:**
  - `propulsion_node` **debe** tener watchdog (`0.5–1.0 s`) que envíe `1500 µs` si se pierde `/cmd_vel`.
  - Al cerrar (`SIGINT`/`SIGTERM`), siempre enviar `1500 µs` antes de liberar PWM/GPIO.
  - Recordar siempre al usuario **retirar las hélices** antes de pruebas en banco.

### Visión (Cámara + AI HAT o Jetson Nano embarcada)
- Soporta **Picamera2 (CSI)** y **OpenCV (USB)**.
- La inferencia de detección de botellas puede correr en **Pi 5 + AI HAT** (local) o en una **Jetson Nano embarcada** conectada a la Pi 5 por red local (mismo `ROS_DOMAIN_ID`).
- Mantener `trash_detector_node` desacoplado de `visual_servoing_node`: el detector solo publica `/vision/detections` y nunca toca motores.

### GPS e IMU/Brújula (OzzMaker BerryGPS-IMU)
- El módulo **BerryGPS-IMU** provee GPS (`gpsd` en `127.0.0.1:2947` o serial NMEA) **e IMU/magnetómetro por I2C (`/dev/i2c-1`)**.
- Antes de escribir el driver final de `imu_node`, verificar en la Pi con `i2cdetect -y 1` los chips exactos de la versión del BerryGPS-IMU (v3/v4 suelen traer LSM6DSL + LIS3MDL o LSM9DS1 + BMP388).
- Recordar que el magnetómetro requiere calibración hard-iron/soft-iron lejos de cables de potencia de los motores brushless para dar un rumbo fiable.

### Sistema de Recolección (Compuerta con Servos)
- Hardware aún no definitivo; la idea inicial es abrir/cerrar una compuerta mediante servos.
- Diseñar `collector_node` con interfaz abstracta (`CollectTrash.action` + `/collector/set_gate`) y soporte `use_sim:=true`.
- Dejar previsto en los mensajes el campo opcional `capture_confirmed` por si en el futuro se incorpora un sensor de confirmación en la cesta (inicialmente el conteo es lógico).

### Sensores Opcionales / Futuros (Puerta Abierta)
- **Sensor de profundidad (`/depth/range`)**: aún no confirmado; no bloquear ninguna fase por él, pero respetar el tópico estándar `sensor_msgs/Range` y `depth_link` en TF2 para enchufarlo fácilmente si se integra.
- **Monitoreo de batería (`/battery/state`)**: opcional para forzar `RETURN_HOME` automático en el futuro.

---

## 4. Consideraciones de Docker en Raspberry Pi 5

Al configurar `Dockerfile` / `docker-compose.yml` para la Pi 5 (arquitectura **ARM64 / `linux/arm64`**):
- Usar **`network_mode: host`** (imprescindible para DDS entre contenedores/Jetson Nano y para conectar con `gpsd` en `127.0.0.1:2947`).
- Configurar `ROS_DOMAIN_ID` explícito (ej. `ROS_DOMAIN_ID=42`).
- Mapear dispositivos y volúmenes del host según los periféricos activos:
  - `/sys/class/pwm:/sys/class/pwm` (PWM hardware RP1)
  - `/dev/gpiochip*` (fallback `lgpio` y servos/GPIO)
  - `/dev/i2c-1` (BerryGPS-IMU)
  - `/dev/video*` (cámara)
  - `/dev/ttyACM*` / `/dev/serial0` (GPS serial si no se usa `gpsd`, y futuro LiDAR)

---

## 5. Buenas Prácticas ROS 2 para los Nodos del Proyecto

1. **Un nodo, una responsabilidad:** nunca mezclar captura de cámara, inferencia IA y control de motores en el mismo nodo.
2. **Parámetros ROS en YAML:** todo lo configurable (`use_sim`, pines, puertos, `max_items`, umbrales, velocidades) se declara con `declare_parameter()` y se carga desde `nahumbot_bringup/config/`.
3. **Callbacks no bloqueantes:** nunca usar `time.sleep()` largos dentro de callbacks; usar `create_timer()` y `MultiThreadedExecutor`.
4. **QoS adecuado:**
   - Sensores de alta frecuencia (cámara, LiDAR, IMU): `SensorDataQoS` (`BEST_EFFORT`, `KEEP_LAST(1-5)`).
   - Comandos de velocidad (`/cmd_vel`): `KEEP_LAST(1)` para no acumular comandos viejos.
   - Estados de misión y recolección: `RELIABLE` (`TRANSIENT_LOCAL` donde aplique).
5. **Actualizar el plan y las instrucciones del usuario al terminar:** al concluir cualquier cambio, marcar `[x]` y registrar decisiones en `01-PLAN-IMPLEMENTACION.md`, y **dejar siempre en `04-INSTRUCCIONES-USUARIO.md` los comandos exactos** (con checkboxes) que el usuario deba ejecutar en su PC o en la Raspberry Pi 5 para compilar, configurar o probar lo implementado.
