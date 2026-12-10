# Arquitectura y Contratos ROS 2 — NahumBotV2

Este documento define el contrato técnico (módulos, paquetes, nodos, tópicos, servicios, acciones, FSM y TF2) que todos los desarrolladores y agentes deben respetar durante la migración.

> **Alcance:** Enfoque 100% en USV autónomo recolector de basura plástica (principalmente botellas). Los módulos heredados de calidad de agua (sensores Arduino TDS/pH/turbidez y bombas de llenado/vaciado) quedan **descartados** de la arquitectura ROS 2.

---

## 1. Los 5 Módulos Funcionales (+ Puente Web)

| Módulo del Robot | Paquete ROS 2 | Responsabilidad |
| :--- | :--- | :--- |
| **Movimiento** | `nahumbot_propulsion` | Control de motores brushless (ESCs bidireccionales), mezcla diferencial `/cmd_vel`, `twist_mux` y watchdog de seguridad. |
| **Recolección** | `nahumbot_collector` | Accionamiento del mecanismo recolector (inicialmente compuerta con servos; contrato abstracto para cambios futuros). |
| **Visión** | `nahumbot_vision` | Captura de cámara, detección de basura/botellas (en Pi 5 + AI HAT o Jetson Nano embarcada) y control de aproximación visual. |
| **Localización y Mapeo** | `nahumbot_localization` | GPS + IMU/brújula (BerryGPS-IMU), LiDAR, fusión (`robot_localization`), SLAM (`slam_toolbox`), Nav2 y sensor de profundidad opcional. |
| **Misión (Cerebro)** | `nahumbot_mission` | Coordinador central (FSM): ciclo `HOME → recoger X botellas → volver a HOME → esperar descarga manual → repetir hasta parada`. |
| **Puente Interfaz** *(soporte)* | `nahumbot_bridge` | Traduce el frontend FastAPI/WebSocket actual a tópicos y servicios ROS 2. |

---

## 2. Mapa de Nodos y Comunicación

```text
                        ┌─────────────────────────┐
                        │   Frontend Web Actual   │
                        └────────────┬────────────┘
                                     │ HTTP REST + WebSockets (puerto 8050)
                        ┌────────────▼────────────┐
                        │     web_bridge_node     │
                        └──┬─────────┬─────────┬──┘
             /cmd_vel_manual         │         │ /gps/fix, /imu/data, /camera/.../compressed,
                           │         │         │ /mission/state, /collector/status
                           │  Servicios misión │
                           │         ▼         │
                           │  ┌────────────────┴───────┐
                           │  │  mission_manager_node  │◄─── /vision/detections
                           │  │    (FSM / Cerebro)     │◄─── /collector/status
                           │  └───┬───────────────┬────┘◄─── /odometry/filtered (o /gps/fix + /imu/data)
                           │      │               │
         ┌─────────────────┘      │               │ Action: /collector/collect
         │       ┌────────────────┘               ▼
         │       │                        ┌───────────────┐
         │       │  habilita / objetivo   │ collector_node│ ──► Servos compuerta
         │       ├──────────────────┐     └───────────────┘
         │       ▼                  ▼
         │  ┌──────────────┐  ┌───────────────────┐
         │  │waypoint_nav  │  │visual_servoing    │
         │  │(luego Nav2)  │  │(acercamiento)     │
         │  └──────┬───────┘  └─────────┬─────────┘
         │  /cmd_vel_nav          /cmd_vel_vision
         ▼         ▼                    ▼
     ┌────────────────────────────────────────┐
     │               twist_mux                │  (paquete oficial ROS 2)
     └───────────────────┬────────────────────┘
                         │ /cmd_vel (geometry_msgs/Twist)
                         ▼
                 ┌───────────────┐
                 │propulsion_node│ ──► ESC Izq (GPIO 18) + ESC Der (GPIO 13)
                 └───────────────┘
```

### Topología flexible para Visión (Pi 5 + AI HAT vs Jetson Nano embarcada)
La arquitectura soporta **ambas opciones sin cambiar los contratos**:
- **Opción A — Pi 5 + AI HAT (un solo computador):** `camera_node` y `trash_detector_node` corren en el contenedor ROS 2 de la Raspberry Pi 5.
- **Opción B — Pi 5 + Jetson Nano embarcada (dos computadores en red local Ethernet/USB):** `camera_node` y `trash_detector_node` corren en la Jetson Nano con el mismo `ROS_DOMAIN_ID`. La Jetson publica `/vision/detections` (mensajes muy livianos) y `/vision/debug_image` (JPEG comprimido) hacia la Raspberry Pi 5, evitando enviar video sin comprimir por red.

---

## 3. Catálogo de Tópicos

| Tópico | Tipo de Mensaje | Publicador | Suscriptores | Notas |
| :--- | :--- | :--- | :--- | :--- |
| `/cmd_vel_manual` | `geometry_msgs/Twist` | `web_bridge_node` | `twist_mux` | Prioridad alta (teleop). |
| `/cmd_vel_vision` | `geometry_msgs/Twist` | `visual_servoing_node` | `twist_mux` | Prioridad media (aproximación a botella). |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `waypoint_nav_node` / `Nav2` | `twist_mux` | Prioridad base (patrulla / regreso a HOME). |
| `/cmd_vel` | `geometry_msgs/Twist` | `twist_mux` | `propulsion_node` | Salida única hacia motores. |
| `/propulsion/status` | `nahumbot_interfaces/PropulsionStatus` | `propulsion_node` | `mission_manager_node`, `web_bridge_node` | Pulsos PWM, armado, watchdog, estop. |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_node` | `trash_detector_node` | Frame local para inferencia. |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `camera_node` | `web_bridge_node` | JPEG directo para `/socket-camera`. |
| `/vision/detections` | `nahumbot_interfaces/TrashDetectionArray` | `trash_detector_node` | `visual_servoing_node`, `mission_manager_node` | Detecciones de botellas/basura. |
| `/vision/debug_image` | `sensor_msgs/CompressedImage` | `trash_detector_node` | `web_bridge_node` (opcional) | Imagen anotada con bounding boxes. |
| `/gps/fix` | `sensor_msgs/NavSatFix` | `gps_node` | `waypoint_nav_node`, `trajectory_logger_node`, `web_bridge_node`, `navsat_transform_node` | Coordenadas GPS (BerryGPS-IMU). |
| `/gps/vel` | `geometry_msgs/TwistStamped` | `gps_node` | `web_bridge_node` | Velocidad y track GPS. |
| `/imu/data` | `sensor_msgs/Imu` | `imu_node` | `waypoint_nav_node`, `ekf_node`, `web_bridge_node` | Orientación/brújula real (BerryGPS-IMU). |
| `/imu/mag` | `sensor_msgs/MagneticField` | `imu_node` | Diagnóstico / calibración | Magnetómetro crudo/calibrado. |
| `/collector/status` | `nahumbot_interfaces/CollectorStatus` | `collector_node` | `mission_manager_node`, `web_bridge_node` | Estado compuerta + campo opcional `capture_confirmed`. |
| `/mission/state` | `nahumbot_interfaces/MissionState` | `mission_manager_node` | `web_bridge_node` | Modo, subestado FSM, `collected_count`/`max_items`. |
| `/scan` *(Fase 5)* | `sensor_msgs/LaserScan` | `lidar_node` | `slam_toolbox`, `Nav2` | Obstáculos 2D y mapeo. |
| `/map` *(Fase 5)* | `nav_msgs/OccupancyGrid` | `slam_toolbox` | `Nav2`, `web_bridge_node` | Mapa interno de obstáculos. |
| `/odometry/filtered` *(Fase 5)* | `nav_msgs/Odometry` | `ekf_node` | `Nav2`, `mission_manager_node` | Pose fusionada GPS + IMU. |
| `/depth/range` *(Opcional/Futuro)* | `sensor_msgs/Range` | `depth_node` | `Nav2` (costmap), `mission_manager_node` | Profundidad del agua para evitar encallar. |
| `/battery/state` *(Opcional/Futuro)* | `sensor_msgs/BatteryState` | `battery_node` | `mission_manager_node`, `web_bridge_node` | Voltaje/carga para forzar `RETURN_HOME`. |

---

## 4. Catálogo de Servicios y Acciones

### Servicios (`*.srv`)
| Servicio | Tipo | Servidor | Propósito |
| :--- | :--- | :--- | :--- |
| `/propulsion/arm` | `std_srvs/SetBool` | `propulsion_node` | Armar / desarmar ESCs manualmente. |
| `/propulsion/estop` | `std_srvs/Trigger` | `propulsion_node` | Parada de emergencia inmediata (bloquea movimiento hasta rearme). |
| `/mission/set_mode` | `nahumbot_interfaces/SetMissionMode` | `mission_manager_node` | Cambiar modo (`IDLE`, `MANUAL`, `AUTONOMOUS_TRASH`, `RETURN_HOME`, `ESTOP`). |
| `/mission/set_waypoints` | `nahumbot_interfaces/SetWaypoints` | `mission_manager_node` | Cargar área o puntos de patrullaje. |
| `/mission/set_home` | `std_srvs/Trigger` | `mission_manager_node` | Fijar la posición actual como punto de partida (`home_pose`). |
| `/mission/confirm_unload` | `std_srvs/Trigger` | `mission_manager_node` | Confirmar descarga manual en `HOME`, resetear `collected_count = 0` y reanudar patrullaje. |
| `/mission/stop` | `std_srvs/Trigger` | `mission_manager_node` | Detener la misión autónoma y volver a `IDLE`. |
| `/collector/set_gate` | `std_srvs/SetBool` | `collector_node` | Abrir (`true`) o cerrar (`false`) compuerta manualmente para pruebas. |
| `/vision/set_detector_enabled` | `std_srvs/SetBool` | `trash_detector_node` | Pausar/reanudar inferencia cuando está en modo manual/espera. |

### Acciones (`*.action`)
| Acción | Tipo | Servidor | Cliente | Propósito |
| :--- | :--- | :--- | :--- | :--- |
| `/collector/collect` | `nahumbot_interfaces/CollectTrash` | `collector_node` | `mission_manager_node` | Ejecuta secuencia de captura (abrir compuerta → espera → cerrar compuerta), reporta progreso y permite cancelación. |

---

## 5. Convención de Conversión `/cmd_vel` → Motores Diferenciales

En `propulsion_node`, `geometry_msgs/Twist` sigue REP-103:
- `linear.x` en `[-1.0, +1.0]`: `+` proa (adelante), `-` popa (reversa).
- `angular.z` en `[-1.0, +1.0]`: `+` giro izquierda (babor), `-` giro derecha (estribor).

```python
left  = clamp(linear_x - angular_z, -1.0, 1.0)
right = clamp(linear_x + angular_z, -1.0, 1.0)

pulse_left_us  = 1500 + int(round(left  * 500 * speed_scale))
pulse_right_us = 1500 + int(round(right * 500 * speed_scale))
```

---

## 6. Máquina de Estados del `mission_manager_node`

Ciclo operativo: **guardar `HOME` → patrullar → acercarse a botella → recolectar (hasta `X` botellas) → volver a `HOME` → esperar descarga manual → volver a salir hasta orden de parada**.

```text
            ┌──────────┐
            │   IDLE   │◄─────────────────────── /mission/stop
            └────┬─────┘
        ┌────────┼───────────┐
        ▼        ▼           ▼
   ┌────────┐ ┌──────┐ ┌──────────────────┐
   │ MANUAL │ │ESTOP │ │ AUTONOMOUS_TRASH │ (guarda home_pose, collected_count = 0)
   └────────┘ └──────┘ └────────┬─────────┘
                                │
                 ┌──────────────▼──────────────┐
                 │       PATROL_WAYPOINTS      │◄───────────────────────────┐
                 └──────────────┬──────────────┘                            │
                 botella detectada                                          │
                 (N frames seguidos)                                        │
                                ▼                                           │
                 ┌─────────────────────────────┐                            │
                 │       APPROACH_TRASH        │                            │
                 └──────────────┬──────────────┘                            │
                  en rango de captura                                       │
                                ▼                                           │
                 ┌─────────────────────────────┐                            │
                 │           COLLECT           │ (collected_count += 1)     │
                 └──────┬───────────────┬──────┘                            │
                        │               │ collected_count < max_items       │
   collected_count >= max_items         └───────────────────────────────────┘
   (o batería baja / orden manual)                                          │
                        ▼                                                   │
                 ┌─────────────────────────────┐                            │
                 │         RETURN_HOME         │                            │
                 └──────────────┬──────────────┘                            │
                   llegó a home_pose                                        │
                                ▼                                           │
                 ┌─────────────────────────────┐   /mission/confirm_unload  │
                 │       WAIT_FOR_UNLOAD       ├────────────────────────────┘
                 │  (motores en neutro, avisa  │   (collected_count = 0)
                 │   para descarga manual)     │
                 └─────────────────────────────┘
```
*Reglas de seguridad:*
- Desde **cualquier** estado se puede pasar inmediatamente a `ESTOP` o `MANUAL`.
- El conteo `collected_count` inicialmente es **lógico** (se incrementa al completar `COLLECT`), dejando prevista en `CollectorStatus` / `CollectTrash.Result` la bandera `capture_confirmed` por si en el futuro se añade un sensor en la cesta.

---

## 7. Nota Técnica sobre Localización y SLAM en Agua

- **Cerca de orillas, muelles u obstáculos:** LiDAR (`/scan`) + `slam_toolbox` construyen el mapa interno (`/map`) y `Nav2` planifica trayectorias evitando colisiones.
- **En agua abierta (sin estructuras al alcance del LiDAR):** la localización global se sostiene con **GPS + IMU/brújula (`robot_localization`)**, mientras el LiDAR y (si se añade) el sensor de profundidad (`/depth/range`) alimentan el **costmap local de Nav2** para evasión reactiva y prevención de encallamiento.

---

## 8. Mapeo de Código Legacy (`src/`) → ROS 2 (`ros2_ws/src/`)

| Archivo Legacy Actual | Destino en ROS 2 | Acción |
| :--- | :--- | :--- |
| `src/motor/brushless_movement.py` | `nahumbot_propulsion` | Refactorizar a clase driver (`BrushlessController`) sin inicialización global en `import`, envuelta por `propulsion_node`. |
| `src/camera/main.py` | `nahumbot_vision` | Reutilizar `_Picamera2Capture` y `_OpenCVCapture` dentro de `camera_node`. |
| `src/motor/ball_follower.py` | `nahumbot_vision` | Dividir en `trash_detector_node` (detección) y `visual_servoing_node` (control `/cmd_vel_vision`). |
| `src/gps/arduino_gps.py` | `nahumbot_localization` | Reutilizar lectura `gpsd` / NMEA en `gps_node` (complementado por `imu_node` para BerryGPS-IMU). |
| `src/gps/trajectory_logger.py` | `nahumbot_localization` | Envolver en `trajectory_logger_node` suscrito a `/gps/fix`. |
| `src/server/map_mode.py` | `nahumbot_mission` | Reutilizar fórmulas Haversine/bearing en `waypoint_nav_node` (sin `sleep` bloqueante). |
| `src/server/main.py` | `nahumbot_bridge` + `nahumbot_mission` | El estado y control pasan a `mission_manager_node`; FastAPI queda como `web_bridge_node` delgado. |
| `src/run.py` + `src/constants.py` | `nahumbot_bringup` | Reemplazar flags CLI y variables globales por `.launch.py` y parámetros YAML. |
| `src/waterbomb/` y `src/arduino/` | *(Descartados)* | No se migran a ROS 2; se conservan en `src/` solo como código histórico legacy. |

---

## 9. Árbol de Transformaciones (TF2)

```text
map (Fase 5: slam_toolbox / robot_localization)
 └── odom (Fase 5: EKF GPS + IMU)
      └── base_link (centro geométrico del USV: +X proa, +Y babor, +Z arriba)
           ├── gps_link     (antena BerryGPS-IMU)
           ├── imu_link     (sensor IMU/brújula BerryGPS-IMU)
           ├── camera_link  (posición e inclinación de la cámara)
           ├── lidar_link   (Fase 5: LiDAR 2D)
           └── depth_link   (Opcional/Futuro: sensor de profundidad)
```
