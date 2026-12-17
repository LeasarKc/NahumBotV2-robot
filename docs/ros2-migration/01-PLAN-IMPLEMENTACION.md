# Plan de Implementación Paso a Paso — Migración a ROS 2

> **Instrucciones de mantenimiento:** Marca cada ítem con `[x]` únicamente cuando esté implementado y verificado (o `[x] (código listo, pendiente prueba en Pi)` si se desarrolló en PC sin ejecutar aún en la Raspberry Pi 5).

---

## Fase 0 — Entorno ROS 2 (Docker en Raspberry Pi 5) y Estructura Base

**Objetivo:** Tener el contenedor ROS 2 configurado con acceso al hardware de la Pi 5 y el workspace base creado en el repositorio.

- [x] Instalar Docker y ROS 2 en la Raspberry Pi 5.
- [x] Confirmar versión exacta de ROS 2 usada en el contenedor: **`ros:lyrical-ros-core` (ROS 2 Lyrical)**.
- [x] Agregar `.gitattributes` en la raíz del repo forzando finales de línea `LF` para scripts, YAML, XML, interfaces ROS y Python.
- [x] Crear `docker/` (`Dockerfile`, `docker-compose.yml`, `entrypoint.sh`) con:
  - [x] `network_mode: host` (para DDS / comunicación ROS 2 con posible Jetson Nano embarcada y acceso a `gpsd` en `127.0.0.1:2947`).
  - [x] Mapeo de dispositivos y volúmenes: `/sys/class/pwm`, `/dev` (incluye `gpiochip*`, `i2c-1`, `video*`, `ttyACM*`, `serial0`).
  - [x] Paquetes ROS 2 base: `twist-mux`, `robot-state-publisher`, `xacro`, `cv-bridge`, `image-transport`, `compressed-image-transport`, `tf2-ros`, `tf2-tools`, `rosidl-default-*`.
  - [x] Dependencias Python necesarias (`pynmea2`, `pyserial`, `smbus2`, `fastapi`, `uvicorn`, `lgpio`, `opencv-python`).
- [x] Crear el workspace `ros2_ws/src/` dentro del repositorio con los paquetes definidos en `02-ARQUITECTURA-Y-CONTRATOS.md`:
  - [x] `nahumbot_interfaces` (`ament_cmake` para `.msg`, `.srv`, `.action`).
  - [x] `nahumbot_description` (URDF/xacro + TF estáticas).
  - [x] `nahumbot_propulsion` (`ament_python`).
  - [x] `nahumbot_vision` (`ament_python`).
  - [x] `nahumbot_localization` (`ament_python`).
  - [x] `nahumbot_collector` (`ament_python`).
  - [x] `nahumbot_mission` (`ament_python`).
  - [x] `nahumbot_bridge` (`ament_python`).
  - [x] `nahumbot_bringup` (`ament_python` con `.launch.py` y YAMLs).
- [x] Verificar en la Raspberry Pi 5 que `docker compose build` y `colcon build` compilan limpio dentro del contenedor Docker.

**Criterio de salida Fase 0:** `colcon build` y `source install/setup.bash` funcionan sin errores dentro del contenedor en la Pi 5.

---

## Fase 1 — Movimiento (`propulsion_node`) + `twist_mux` + Puente Web (Paridad Manual)

**Objetivo:** Controlar el USV manualmente desde la interfaz actual exactamente igual que hoy, pero ya corriendo sobre ROS 2 con seguridad (watchdog).

### 1.1 Interfaces mínimas (`nahumbot_interfaces`)
- [x] Definir `msg/PropulsionStatus.msg` (pulsos PWM izq/der, armado, estop, modo sim, watchdog activo).
- [x] Compilar `nahumbot_interfaces` y verificar con `ros2 interface show nahumbot_interfaces/msg/PropulsionStatus`.

### 1.2 Nodo de propulsión (`nahumbot_propulsion`)
- [x] Adaptar `src/motor/brushless_movement.py` a una clase driver reutilizable (`BrushlessController`) sin efectos secundarios al importar (sin armar ESC automáticamente en `import`).
- [x] Crear `propulsion_node`:
  - [x] Parámetros ROS: `use_sim` (bool), `max_speed_pct`, `watchdog_timeout_s` (default `0.75`), `arming_seconds` (`2.0`), `reverse_neutral_pause_s` (`0.08`), `invert_left`, `invert_right`.
  - [x] Suscriptor a `/cmd_vel` (`geometry_msgs/Twist`): convertir `(linear.x, angular.z)` a mezcla diferencial en pulsos `1000..2000 µs`.
  - [x] Timer watchdog: si pasan `watchdog_timeout_s` sin recibir `/cmd_vel`, enviar `1500 µs` a ambos ESC.
  - [x] Servicio `/propulsion/arm` (`std_srvs/SetBool`).
  - [x] Servicio `/propulsion/estop` (`std_srvs/Trigger`).
  - [x] Publicador `/propulsion/status` (`nahumbot_interfaces/PropulsionStatus`).
  - [x] Apagado seguro (`shutdown_safe` / señal SIGINT): devolver ambos ESC a `1500 µs` y liberar PWM/GPIO.
- [x] Configurar `twist_mux` (`config/twist_mux.yaml`) con prioridades: `estop` > `manual` (`/cmd_vel_manual`) > `vision` (`/cmd_vel_vision`) > `nav` (`/cmd_vel_nav`).

### 1.3 Puente Web (`nahumbot_bridge`)
- [x] Crear `web_bridge_node` (FastAPI + `rclpy`) exponiendo los endpoints actuales de control manual:
  - [x] `POST /control-robot` → publica en `/cmd_vel_manual` (con timer de refresco a 10 Hz mientras la acción esté activa, respetando el watchdog).
  - [x] `PUT /change-speed` → ajusta escala de velocidad manual.
  - [x] `GET /current-status` → lee estado actual de los tópicos ROS 2 (`/propulsion/status`).
- [x] Crear launch file `bringup_manual.launch.py` (lanza `propulsion_node`, `twist_mux` y `web_bridge_node` con argumento `use_sim:=true|false`).

### 1.4 Verificación Fase 1
- [x] Prueba en simulación (`use_sim:=true`): mover desde la interfaz / Swagger y verificar `/cmd_vel` y `/propulsion/status`.
- [x] Prueba en banco en la Pi 5 (**sin hélices**): verificar armado en `1500 µs`, avance, reversa, giros y parada automática al cortar `/cmd_vel`.

---

## Fase 2 — Sensores Base: Cámara, GPS + IMU (BerryGPS-IMU) y TF2

**Objetivo:** Migrar cámara, GPS e IMU/brújula (BerryGPS-IMU) a nodos ROS 2 independientes y alimentar la interfaz actual + herramientas ROS 2 (RViz2/Foxglove).

### 2.1 Descripción del USV (`nahumbot_description`)
- [x] Crear URDF/xacro básico del USV (`urdf/nahumbot.urdf.xacro`) con frames: `base_link`, `gps_link`, `imu_link`, `camera_link` (y placeholders opcionales para `lidar_link`, `depth_link`).
- [x] Agregar `robot_state_publisher` al launch file (`bringup_sensors.launch.py`).

### 2.2 Nodo de Cámara (`nahumbot_vision`)
- [x] Crear `camera_node` reutilizando la lógica de `src/camera/main.py` (soporte `picamera2` + fallback `opencv`, `flip_mode`, `lens_position`, `jpeg_quality`, `use_sim` con frame sintético).
- [x] Publicar `/camera/image_raw` (`sensor_msgs/Image`) y `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`).
- [x] Conectar `web_bridge_node` (`/socket-camera`) como suscriptor de `/camera/image_raw/compressed` (evitando recodificar JPEG).

### 2.3 Nodos de GPS, IMU/Brújula y Logger (`nahumbot_localization`)
- [x] Crear `gps_node` (`gps_driver.py`) reutilizando `src/gps/arduino_gps.py` (`gpsd` / serial NMEA / simulación por parámetros ROS) publicando `/gps/fix` (`NavSatFix`) y `/gps/vel` (`TwistStamped`).
- [x] Crear `imu_node` con auto-detección de **OzzMaker BerryGPS-IMU** (v4 `LSM6DSL+LIS3MDL` / v3 `LSM9DS1` en `/dev/i2c-1`) y soporte `use_sim`, publicando `/imu/data` (`sensor_msgs/Imu`) y `/imu/mag` (`sensor_msgs/MagneticField`). *(Pendiente conectar físicamente el BerryGPS-IMU a I2C-1 para validar en hardware real.)*
- [x] Crear `trajectory_logger_node` suscribiéndose a `/gps/fix` para mantener compatibilidad con `trayectoria.csv` y `/trajectory-log`.
- [x] Conectar `web_bridge_node` (`/current-location`, `/trajectory-log`, `/trajectory-log/download`) como suscriptor de `/gps/fix`, `/gps/vel` y orientación real de `/imu/data`.

### 2.4 Verificación Fase 2
- [x] Verificar stream de cámara (simulación + **cámara CSI real `ov64a40`** vía `host_camera_stream.py`), propulsión hardware (`hw_pwm`) y 3 WebSockets (`/socket-camera`, `/current-location`, `/socket-status`) en el frontend.
- [ ] *(Pendiente)* Prueba de GPS en exterior (con fix satelital) + diagnosticar/reparar o reemplazar IMU del **BerryGPS-IMU v4** (no responde en `i2c-1` pese a cableado verificado; posible daño físico por caída) + verificar árbol TF con `ros2 run tf2_tools view_frames`.

---

## Fase 3 — Visión de Botellas/Basura y Sistema de Recolección (Compuerta con Servos)

**Objetivo:** Desacoplar la detección visual del control de motores e implementar el nodo de recolección con interfaz abstracta (compuerta con servos por defecto).

### 3.1 Interfaces de Visión y Recolección (`nahumbot_interfaces`)
- [x] Definir `msg/TrashDetection.msg` (clase, confianza, `cx_norm`, `cy_norm`, ancho/alto normalizados, distancia estimada, ángulo horizontal estimado).
- [x] Definir `msg/TrashDetectionArray.msg` (header, `backend`, `inference_ms` + lista de `TrashDetection`).
- [x] Definir `msg/CollectorStatus.msg` (estado de compuerta, activo, `use_sim`, `total_collected`, y campo opcional `capture_confirmed` para futuro sensor de cesta).
- [x] Definir `action/CollectTrash.action` (goal: duración/modo; feedback: fase y progreso; result: éxito, `capture_confirmed` y mensaje).

### 3.2 Percepción y Control Visual (`nahumbot_vision`)
- [x] Crear `trash_detector_node` compatible tanto con **Pi 5 + AI HAT** (local) como con **Jetson Orin Nano** (nodo remoto en mismo `ROS_DOMAIN_ID=42` suscribiendo a `/camera/image_raw/compressed`):
  - [x] Suscribe a `/camera/image_raw/compressed` y publica `/vision/detections` (`TrashDetectionArray`) y `/vision/debug_image` (`CompressedImage` con bounding boxes, etiquetas y latencia ms).
  - [x] **Paso 3.2a:** Backend HSV implementado para validar el pipeline completo en simulación.
  - [x] **Paso 3.2b:** Backend YOLO genérico (`backend:=yolo`, `model_path:=yolo11n.pt` o cualquier `.pt`/`.onnx`/`.engine`) implementado y listo para conectar modelos definitivos al terminar entrenamiento.
- [x] Crear `visual_servoing_node`:
  - [x] Suscribe a `/vision/detections` y publica `/cmd_vel_vision` con control proporcional cuando está habilitado (`/vision/set_servoing_enabled`).

### 3.3 Sistema de Recolección (`nahumbot_collector`)
- [ ] Definir el diseño mecánico y pines PWM de los servos de la compuerta (pendiente de construcción).
- [x] Crear `collector_node`:
  - [x] Action Server `/collector/collect` (`CollectTrash.action`): secuencia abrir compuerta → esperar entrada (cancelable) → cerrar compuerta (con soporte `use_sim:=true`).
  - [x] Servicio `/collector/set_gate` (`std_srvs/SetBool`: `true`=abrir, `false`=cerrar) para pruebas manuales.
  - [x] Publicador `/collector/status` + panel de pruebas en el frontend (`CollectorPanel.tsx`) y toggle de etiquetas IA en `VideoFeed.tsx`.

### 3.4 Verificación Fase 3
- [ ] Con una botella frente a la cámara, comprobar detección en `/vision/detections`, generación de `/cmd_vel_vision` y ejecución completa de `/collector/collect`.

---

## Fase 4 — Coordinador / Cerebro de Misión (`nahumbot_mission`)

**Objetivo:** Implementar el ciclo autónomo completo: **salir de `HOME` → recoger hasta `X` botellas → volver a `HOME` → esperar descarga manual → volver a salir hasta orden de parada**.

### 4.1 Interfaces de Misión (`nahumbot_interfaces`)
- [ ] Definir `srv/SetMissionMode.srv` (`IDLE`, `MANUAL`, `AUTONOMOUS_TRASH`, `RETURN_HOME`, `ESTOP`).
- [ ] Definir `srv/SetWaypoints.srv` (ruta de búsqueda/patrullaje y/o zona de operación).
- [ ] Definir `msg/MissionState.msg` (modo activo, subestado FSM, `collected_count`, `max_items`, `home_set`, objetivo actual).

### 4.2 Controlador de Waypoints y Coordinador
- [ ] Crear `waypoint_nav_node` (migrando `src/server/map_mode.py` con control proporcional usando rumbo real de BerryGPS-IMU, sin `sleep` bloqueante) publicando `/cmd_vel_nav`.
- [ ] Crear `mission_manager_node` (FSM):
  - [ ] Parámetros ROS: `max_items` (`X` botellas por ciclo), `geofence_radius_m` (opcional), `approach_confirm_frames`.
  - [ ] Guarda automáticamente `home_pose` al iniciar la misión (y permite sobreescribirla con `/mission/set_home`).
  - [ ] Ciclo autónomo: `PATROL_WAYPOINTS` → (botella detectada) → `APPROACH_TRASH` → `COLLECT` (incrementa `collected_count`) → si `collected_count < max_items` vuelve a `PATROL_WAYPOINTS`, si `collected_count >= max_items` pasa a `RETURN_HOME`.
  - [ ] Estado `WAIT_FOR_UNLOAD` al llegar a `HOME`: detiene motores, notifica en `/mission/state` y espera `/mission/confirm_unload` (`std_srvs/Trigger`) para resetear `collected_count = 0` y retomar `PATROL_WAYPOINTS`.
  - [ ] Servicio `/mission/stop` (`std_srvs/Trigger`) para detener la misión de forma limpia desde cualquier estado.
  - [ ] Conectar endpoints de `web_bridge_node` a los servicios de misión (`set_mode`, `set_waypoints`, `confirm_unload`, `stop`).

### 4.3 Verificación Fase 4
- [ ] Probar ciclo completo en simulación (`use_sim:=true`) con `max_items:=2`: `PATROL` → `APPROACH` → `COLLECT` (x2) → `RETURN_HOME` → `WAIT_FOR_UNLOAD` → `confirm_unload` → nueva salida → `stop`.
- [ ] Probar en agua en entorno controlado.

---

## Fase 5 — Localización Avanzada, SLAM, Evasión de Obstáculos y Sensores Opcionales

**Objetivo:** Construir mapa interno, fusionar sensores y evitar obstáculos (y opcionalmente zonas poco profundas).

- [x] Integrar LiDAR en `ldlidar_node` (driver para **LDROBOT STL-19P / LD19** y **FHL-LD20** sobre USB, más `lidar_sim_node`) publicando `/scan` (`sensor_msgs/LaserScan`) + visualización 2D en tiempo real en el frontend (`/socket-lidar` → `LidarView.tsx`). *(Ambos modelos probados y validados el 2026-12-17; preferencia por STL-19P/LD19. Pendiente medir posición física final de `lidar_link` en `nahumbot.urdf.xacro`.)*
- [ ] Configurar `robot_localization` (`ekf_node` + `navsat_transform_node`) para fusionar `/gps/fix` + `/imu/data` y publicar `/odometry/filtered` y TF `map -> odom -> base_link`.
- [ ] Configurar `slam_toolbox` (`/map`) + **Nav2** (costmaps locales/globales con `/scan`) para reemplazar `waypoint_nav_node` y añadir evasión automática de obstáculos.
- [ ] *(Opcional / Futuro)* Integrar sensor de profundidad (`depth_node` publicando `/depth/range`, `sensor_msgs/Range`) al costmap local de Nav2 y a la seguridad de misión para evitar encallar.
- [ ] *(Opcional / Futuro)* Integrar monitoreo de batería (`/battery/state`, `sensor_msgs/BatteryState`) para forzar `RETURN_HOME` por batería baja.
- [ ] *(Opcional / Futuro)* Integrar sensor de confirmación de captura en la cesta en `collector_node`.

---

## Registro de Decisiones y Progreso

> Agrega una fila cada vez que tomes una decisión técnica importante o completes un hito.

| Fecha | Fase | Decisión / Nota |
| :--- | :---: | :--- |
| 2026-12-08 | Fase 0 | Se definió la arquitectura ROS 2 inicial y se creó esta carpeta de seguimiento. ROS 2 ya está instalado con Docker en la Raspberry Pi 5; el desarrollo se realiza en PC Windows aparte. |
| 2026-12-10 | Pre-Fase 0 | Arquitectura refinada: se descartan sensores de calidad de agua y bombas heredadas; visión diseñada para soportar tanto Pi 5 + AI HAT como Jetson Nano embarcada; recolección inicial por compuerta con servos; se aprovecha IMU/brújula integrada en OzzMaker BerryGPS-IMU desde Fase 2; misión definida como ciclo `HOME → X botellas → WAIT_FOR_UNLOAD (descarga manual) → repetir hasta parada`; sensor de profundidad y sensor de confirmación de captura quedan previstos como opcionales/futuros. |
| 2026-12-10 | Fase 0 | Base Docker fijada en `ros:lyrical-ros-core` (`ROS_DISTRO=lyrical`, `ROS_DOMAIN_ID=42`). Se crearon `.gitattributes`, `docker/` (`Dockerfile`, `docker-compose.yml`, `entrypoint.sh`) y el esqueleto de los 9 paquetes en `ros2_ws/src/`. Compilación verificada en Raspberry Pi 5 (`9 packages finished [11.2s]`). Nota para Fase 2: `/dev/i2c-1` no está habilitado todavía en el host de la Pi (`raspi-config` → Interface Options → I2C). |
| 2026-12-16 | Fase 1 | Fase 1 completada y validada en Raspberry Pi 5 tanto en modo simulación (`use_sim:=true`) como con motores brushless reales (`use_sim:=false`) sobre ROS 2 (`propulsion_node`, `twist_mux` y `web_bridge_node`). Listo para iniciar Fase 2 (Cámara, GPS + BerryGPS-IMU y TF2). |
| 2026-12-16 | Fase 2 | Implementados `nahumbot.urdf.xacro`, `camera_node` (con puente MJPEG `docker/host_camera_stream.py` para Pi Camera CSI `ov64a40`), `gps_node`, `imu_node`, `trajectory_logger_node`, `web_bridge_node` (WebSockets completos) y `bringup_sensors.launch.py`. Validados en simulación completa y en hardware real (cámara `ov64a40` + motores `hw_pwm` + `gps_node` conectado a `gpsd`). Pendiente únicamente prueba de GPS en exterior y verificar si el módulo BerryGPS tiene IMU en I2C. |
| 2026-12-17 | Fase 2 / Fase 5 | Confirmado hardware **BerryGPS-IMU v4**; bus `i2c-1` sano (`pinctrl get 2,3` = `SDA1/SCL1 hi`) pero ninguno de los 4 chips responde por I2C (posible daño físico por caída; queda pendiente en Fase 2 sin bloquear avance). Se prioriza integración y visualización en tiempo real del **LiDAR (`/scan`)** antes de Fase 3 para comparar dos modelos físicos de LiDAR. |
| 2026-12-17 | Fase 5 (LiDAR) | Implementado `ldlidar_node.py` (protocolo binario 47B + CRC-8 para LDROBOT) + `lidar_test.launch.py` + visor radar 2D en frontend (`LidarView.tsx`). Probados y validados ambos LiDAR físicos (**LDROBOT STL-19P / LD19** y **FHL-LD20**); preferencia por **STL-19P (LD19)** por mayor alcance (12m) y tamaño compacto. Creado `05-DECISIONES-HARDWARE-Y-SOFTWARE.md`. |
