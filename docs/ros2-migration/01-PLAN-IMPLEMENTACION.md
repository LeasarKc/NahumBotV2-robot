# Plan de Implementación Paso a Paso — Migración a ROS 2

> **Instrucciones de mantenimiento:** Marca cada ítem con `[x]` únicamente cuando esté implementado y verificado (o `[x] (código listo, pendiente prueba en Pi)` si se desarrolló en PC sin ejecutar aún en la Raspberry Pi 5).

---

## Fase 0 — Entorno ROS 2 (Docker en Raspberry Pi 5) y Estructura Base

**Objetivo:** Tener el contenedor ROS 2 configurado con acceso al hardware de la Pi 5 y el workspace base creado en el repositorio.

- [x] Instalar Docker y ROS 2 en la Raspberry Pi 5.
- [ ] Confirmar versión exacta de ROS 2 usada en el contenedor (ej. `jazzy` o `humble`) y anotarla en la tabla de decisiones al final de este documento.
- [ ] Crear `docker/` (o actualizar el `Dockerfile` y `docker-compose.yml` en el repo) con:
  - [ ] `--network=host` (para DDS / comunicación ROS 2 y acceso a `gpsd` en `127.0.0.1:2947`).
  - [ ] Mapeo de dispositivos y volúmenes: `/sys/class/pwm`, `/dev/gpiochip*`, `/dev/video*`, `/dev/ttyACM*`, `/dev/serial0` (según hardware conectado).
  - [ ] Instalación de paquetes ROS 2 base: `twist-mux`, `robot-state-publisher`, `xacro`, `cv-bridge`, `image-transport`, `compressed-image-transport`.
  - [ ] Dependencias Python necesarias (`pynmea2`, `pyserial`, `fastapi`, `uvicorn`, `lgpio`, `opencv-python`).
- [ ] Crear el workspace `ros2_ws/src/` dentro del repositorio con la estructura de paquetes definida en `02-ARQUITECTURA-Y-CONTRATOS.md`:
  - [ ] `nahumbot_interfaces` (CMake / `ament_cmake` para `.msg`, `.srv`, `.action`).
  - [ ] `nahumbot_description` (URDF/xacro + TF estáticas).
  - [ ] `nahumbot_propulsion` (`ament_python`).
  - [ ] `nahumbot_vision` (`ament_python`).
  - [ ] `nahumbot_localization` (`ament_python`).
  - [ ] `nahumbot_collector` (`ament_python`).
  - [ ] `nahumbot_mission` (`ament_python`).
  - [ ] `nahumbot_bridge` (`ament_python`).
  - [ ] `nahumbot_bringup` (`ament_python` o `ament_cmake` con `.launch.py` y YAMLs).
- [ ] Verificar en la Raspberry Pi 5 que `colcon build` compila limpio dentro del contenedor Docker.

**Criterio de salida Fase 0:** `colcon build` y `source install/setup.bash` funcionan sin errores dentro del contenedor en la Pi 5.

---

## Fase 1 — Movimiento (`propulsion_node`) + `twist_mux` + Puente Web (Paridad Manual)

**Objetivo:** Controlar el USV manualmente desde la interfaz actual exactamente igual que hoy, pero ya corriendo sobre ROS 2 con seguridad (watchdog).

### 1.1 Interfaces mínimas (`nahumbot_interfaces`)
- [ ] Definir `msg/PropulsionStatus.msg` (pulsos PWM izq/der, armado, estop, modo sim, watchdog activo).
- [ ] Compilar `nahumbot_interfaces` y verificar con `ros2 interface show`.

### 1.2 Nodo de propulsión (`nahumbot_propulsion`)
- [ ] Adaptar la lógica de `src/motor/brushless_movement.py` a un módulo reutilizable sin efectos secundarios al importar (sin armar ESC automáticamente en `import`).
- [ ] Crear `propulsion_node`:
  - [ ] Parámetros ROS: `use_sim` (bool), `max_speed_pct`, `watchdog_timeout_s` (default `0.75`), `arming_seconds` (`2.0`), `reverse_neutral_pause_s` (`0.08`), `invert_left`, `invert_right`.
  - [ ] Suscriptor a `/cmd_vel` (`geometry_msgs/Twist`): convertir `(linear.x, angular.z)` a mezcla diferencial en pulsos `1000..2000 µs`.
  - [ ] Timer watchdog: si pasan `watchdog_timeout_s` sin recibir `/cmd_vel`, enviar `1500 µs` a ambos ESC.
  - [ ] Servicio `/propulsion/arm` (`std_srvs/SetBool`).
  - [ ] Servicio `/propulsion/estop` (`std_srvs/Trigger`).
  - [ ] Publicador `/propulsion/status` (`nahumbot_interfaces/PropulsionStatus`).
  - [ ] Apagado seguro (`destroy_node` / señal SIGINT): devolver ambos ESC a `1500 µs` y liberar PWM/GPIO.
- [ ] Configurar `twist_mux` (`config/twist_mux.yaml`) con prioridades: `estop` > `manual` (`/cmd_vel_manual`) > `vision` (`/cmd_vel_vision`) > `nav` (`/cmd_vel_nav`).

### 1.3 Puente Web (`nahumbot_bridge`)
- [ ] Crear `web_bridge_node` (FastAPI + `rclpy` en hilos/executor separado) exponiendo los endpoints actuales de control manual:
  - [ ] `POST /control-robot` → publica en `/cmd_vel_manual` (con timer de refresco mientras la acción esté activa, respetando el watchdog).
  - [ ] `PUT /change-speed` → ajusta escala de velocidad manual.
  - [ ] `GET /current-status` → lee estado actual de los tópicos ROS 2.
- [ ] Crear launch file `bringup_manual.launch.py` (lanza `propulsion_node`, `twist_mux` y `web_bridge_node` con argumento `use_sim:=true|false`).

### 1.4 Verificación Fase 1
- [ ] Prueba en simulación (`use_sim:=true`): mover desde la interfaz / Swagger y verificar `/cmd_vel` y `/propulsion/status`.
- [ ] Prueba en banco en la Pi 5 (**sin hélices**): verificar armado en `1500 µs`, avance, reversa, giros y parada automática al cortar `/cmd_vel`.

---

## Fase 2 — Sensores Base: Cámara, GPS y Descripción TF2

**Objetivo:** Migrar cámara y GPS a nodos ROS 2 independientes y alimentar la interfaz actual + herramientas ROS 2 (RViz2/Foxglove).

### 2.1 Descripción del USV (`nahumbot_description`)
- [ ] Crear URDF/xacro básico del USV con frames: `base_link`, `gps_link`, `camera_link` (y placeholders para `imu_link`, `lidar_link`).
- [ ] Agregar `robot_state_publisher` al launch file.

### 2.2 Nodo de Cámara (`nahumbot_vision`)
- [ ] Crear `camera_node` reutilizando `src/camera/main.py` (soporte `picamera2` + fallback `opencv`, `flip_mode`, `lens_position`, `jpeg_quality`, `use_sim`).
- [ ] Publicar `/camera/image_raw` (`sensor_msgs/Image`) y `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`).
- [ ] Conectar `web_bridge_node` (`/socket-camera`) como suscriptor de `/camera/image_raw/compressed` (evitando recodificar JPEG).

### 2.3 Nodo de GPS y Logger (`nahumbot_localization`)
- [ ] Crear `gps_node` reutilizando `src/gps/arduino_gps.py` (`gpsd` / serial NMEA / simulación por parámetros ROS).
- [ ] Publicar:
  - [ ] `/gps/fix` (`sensor_msgs/NavSatFix`) con matriz de covarianza basada en `epx`/`epy`/`error_m`.
  - [ ] `/gps/vel` (`geometry_msgs/TwistStamped`) con velocidad y rumbo.
  - [ ] `/gps/status` (opcional/diagnóstico con `hdop`, `sats_used`, `fix_mode`, `error_m`).
- [ ] Crear `trajectory_logger_node` suscribiéndose a `/gps/fix` para mantener compatibilidad con `trayectoria.csv` y endpoints `/trajectory-log` y `/trajectory-log/download`.
- [ ] Conectar `web_bridge_node` (`/current-location`) como suscriptor de `/gps/fix` y `/gps/vel`.

### 2.4 Verificación Fase 2
- [ ] Verificar stream de cámara y GPS simultáneamente en la interfaz web y con `ros2 topic hz`.
- [ ] Verificar árbol TF con `ros2 run tf2_tools view_frames`.

---

## Fase 3 — Visión de Basura y Sistema de Recolección

**Objetivo:** Desacoplar la detección visual del control de motores e implementar la interfaz del sistema de recolección.

### 3.1 Interfaces de Visión y Recolección (`nahumbot_interfaces`)
- [ ] Definir `msg/TrashDetection.msg` (clase, confianza, `cx_norm`, `cy_norm`, ancho/alto normalizados, distancia estimada, ángulo horizontal estimado).
- [ ] Definir `msg/TrashDetectionArray.msg` (header + lista de `TrashDetection`).
- [ ] Definir `msg/CollectorStatus.msg` (estado, activo, nivel/cesta llena, falla).
- [ ] Definir `action/CollectTrash.action` (goal: timeout/modo; feedback: fase y progreso; result: éxito y mensaje).

### 3.2 Percepción y Control Visual (`nahumbot_vision`)
- [ ] Crear `trash_detector_node`:
  - [ ] Suscribe a `/camera/image_raw` (o `compressed`).
  - [ ] Publica `/vision/detections` (`TrashDetectionArray`) y `/vision/debug_image` (opcional por parámetro).
  - [ ] **Paso 3.2a:** Implementar backend HSV (migrando `src/motor/ball_follower.py`) para validar el pipeline completo.
  - [ ] **Paso 3.2b:** Implementar backend ML para plástico flotante (YOLO ONNX/NCNN optimizado para Raspberry Pi 5).
- [ ] Crear `visual_servoing_node`:
  - [ ] Suscribe a `/vision/detections`.
  - [ ] Controlador proporcional (P/PD) sobre error horizontal (`cx_norm`) y distancia estimada.
  - [ ] Publica `/cmd_vel_vision` solo cuando está habilitado por el coordinador.

### 3.3 Sistema de Recolección (`nahumbot_collector`)
- [ ] Definir el hardware definitivo del mecanismo de recolección (banda transportadora, compuerta/red, brazo, etc.) y su pinout/interfaz.
- [ ] Crear `collector_node`:
  - [ ] Action Server `/collector/collect` (`CollectTrash.action`).
  - [ ] Servicio `/collector/set_manual` para pruebas directas desde interfaz.
  - [ ] Publicador `/collector/status`.
  - [ ] Soporte `use_sim:=true` para probar toda la misión antes de montar el hardware final.
- [ ] *(Opcional / Legado)* Si aún se requiere medir calidad de agua, migrar `src/arduino/main.py` y `src/waterbomb/waterbomb.py` a un paquete/nodo opcional `water_quality_node`.

### 3.4 Verificación Fase 3
- [ ] Con objeto de prueba frente a la cámara, comprobar que `trash_detector_node` publica detecciones, `visual_servoing_node` genera `/cmd_vel_vision` y `collector_node` ejecuta la acción `/collector/collect`.

---

## Fase 4 — Coordinador / Cerebro de Misión (`nahumbot_mission`)

**Objetivo:** Unificar todos los modos del USV bajo un coordinador central determinista (FSM).

### 4.1 Interfaces de Misión (`nahumbot_interfaces`)
- [ ] Definir `srv/SetMissionMode.srv` (`IDLE`, `MANUAL`, `WAYPOINT`, `AUTONOMOUS_TRASH`, `RETURN_HOME`, `ESTOP`).
- [ ] Definir `srv/SetWaypoints.srv` (lista de coordenadas lat/lon).
- [ ] Definir `msg/MissionState.msg` (modo activo, subestado FSM, objetivo actual, conteo de recolecciones).

### 4.2 Controlador de Waypoints y Coordinador
- [ ] Crear `waypoint_nav_node` (migrando `src/server/map_mode.py` con control proporcional de rumbo, reemplazando el `sleep(6)` bloqueante actual) publicando `/cmd_vel_nav`.
- [ ] Crear `mission_manager_node` (FSM):
  - [ ] Gestiona transiciones seguras entre `IDLE`, `MANUAL`, `PATROL_WAYPOINTS`, `APPROACH_TRASH`, `COLLECT`, `RETURN_HOME` y `ESTOP`.
  - [ ] En modo `AUTONOMOUS_TRASH`: navega por waypoints → al detectar basura con confianza sostenida cambia a `APPROACH_TRASH` → al estar en rango dispara acción `/collector/collect` → al terminar retoma patrulla o pasa a `RETURN_HOME` si la cesta está llena.
  - [ ] Conectar `PUT /change-mode` y `PUT /change-target` de `web_bridge_node` a los servicios de `mission_manager_node`.

### 4.3 Verificación Fase 4
- [ ] Probar ciclo completo en simulación (`use_sim:=true`): `PATROL` → detección simulada → `APPROACH_TRASH` → `COLLECT` → retorno a `PATROL` + interrupción inmediata con `MANUAL` o `ESTOP`.
- [ ] Probar en agua en entorno controlado.

---

## Fase 5 — Expansión Autónoma (IMU/Brújula, LiDAR, `robot_localization` y `Nav2`)

**Objetivo:** Mejorar precisión de rumbo, añadir evasión de obstáculos y preparar navegación autónoma robusta.

- [ ] Integrar sensor IMU/magnetómetro real en `imu_node` publicando `/imu/data` (`sensor_msgs/Imu`) — resuelve el pendiente de orientación en modo mapa.
- [ ] Integrar LiDAR en `lidar_node` publicando `/scan` (`sensor_msgs/LaserScan`) y actualizar su transformada en `nahumbot_description`.
- [ ] Configurar `robot_localization` (`ekf_node` + `navsat_transform_node`) para fusionar `/gps/fix` + `/imu/data` y publicar `/odometry/filtered` y TF `map -> odom -> base_link`.
- [ ] Configurar **Nav2** (costmaps locales/globales con `/scan`) para reemplazar `waypoint_nav_node` y añadir evasión automática de obstáculos.
- [ ] *(Opcional)* Evaluar migración de `mission_manager_node` de FSM a Behavior Tree (`py_trees_ros`) si la lógica de misión crece.

---

## Registro de Decisiones y Progreso

> Agrega una fila cada vez que tomes una decisión técnica importante o completes un hito.

| Fecha | Fase | Decisión / Nota |
| :--- | :---: | :--- |
| 2026-12-08 | Fase 0 | Se definió la arquitectura ROS 2 inicial y se creó esta carpeta de seguimiento. ROS 2 ya está instalado con Docker en la Raspberry Pi 5; el desarrollo de código se realiza en PC Windows aparte. |
