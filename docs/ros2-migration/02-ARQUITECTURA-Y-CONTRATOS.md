# Arquitectura y Contratos ROS 2 — NahumBotV2

Este documento define el contrato técnico (paquetes, nodos, tópicos, servicios, acciones y TF2) que todos los desarrolladores y agentes deben respetar durante la migración.

---

## 1. Mapa de Nodos y Comunicación

```text
                        ┌─────────────────────────┐
                        │   Frontend Web Actual   │
                        └────────────┬────────────┘
                                     │ HTTP REST + WebSockets (puerto 8050)
                        ┌────────────▼────────────┐
                        │     web_bridge_node     │
                        └──┬─────────┬─────────┬──┘
             /cmd_vel_manual         │         │ /gps/fix, /camera/.../compressed,
                           │         │         │ /mission/state, /collector/status
                           │  Servicios misión │
                           │         ▼         │
                           │  ┌────────────────┴───────┐
                           │  │  mission_manager_node  │◄─── /vision/detections
                           │  │    (FSM / Cerebro)     │◄─── /collector/status
                           │  └───┬───────────────┬────┘◄─── /gps/fix (o /odometry/filtered)
                           │      │               │
         ┌─────────────────┘      │               │ Action: /collector/collect
         │       ┌────────────────┘               ▼
         │       │                        ┌───────────────┐
         │       │  habilita / objetivo   │ collector_node│
         │       ├──────────────────┐     └───────────────┘
         │       ▼                  ▼
         │  ┌──────────────┐  ┌───────────────────┐
         │  │waypoint_nav  │  │visual_servoing    │
         │  │(futuro Nav2) │  │(acercamiento)     │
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

---

## 2. Catálogo de Tópicos

| Tópico | Tipo de Mensaje | Publicador | Suscriptores | Notas |
| :--- | :--- | :--- | :--- | :--- |
| `/cmd_vel_manual` | `geometry_msgs/Twist` | `web_bridge_node` | `twist_mux` | Prioridad alta (teleop). |
| `/cmd_vel_vision` | `geometry_msgs/Twist` | `visual_servoing_node` | `twist_mux` | Prioridad media. |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `waypoint_nav_node` / `Nav2` | `twist_mux` | Prioridad base. |
| `/cmd_vel` | `geometry_msgs/Twist` | `twist_mux` | `propulsion_node` | Salida única hacia motores. |
| `/propulsion/status` | `nahumbot_interfaces/PropulsionStatus` | `propulsion_node` | `mission_manager_node`, `web_bridge_node` | Pulsos PWM, armado, watchdog. |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_node` | `trash_detector_node` | Frame BGR/RGB sin comprimir. |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `camera_node` | `web_bridge_node` | JPEG directo para `/socket-camera`. |
| `/vision/detections` | `nahumbot_interfaces/TrashDetectionArray` | `trash_detector_node` | `visual_servoing_node`, `mission_manager_node` | Lista de basura detectada. |
| `/vision/debug_image` | `sensor_msgs/CompressedImage` | `trash_detector_node` | `web_bridge_node` (opcional) | Imagen con bounding boxes. |
| `/gps/fix` | `sensor_msgs/NavSatFix` | `gps_node` | `waypoint_nav_node`, `trajectory_logger_node`, `web_bridge_node`, `navsat_transform_node` | Lat, lon, alt y covarianza. |
| `/gps/vel` | `geometry_msgs/TwistStamped` | `gps_node` | `web_bridge_node`, `mission_manager_node` | Velocidad y track. |
| `/collector/status` | `nahumbot_interfaces/CollectorStatus` | `collector_node` | `mission_manager_node`, `web_bridge_node` | Estado del actuador y nivel de carga. |
| `/mission/state` | `nahumbot_interfaces/MissionState` | `mission_manager_node` | `web_bridge_node` | Estado actual de la FSM. |
| `/imu/data` *(Fase 5)* | `sensor_msgs/Imu` | `imu_node` | `ekf_node` | Orientación real (brújula + giroscopio). |
| `/scan` *(Fase 5)* | `sensor_msgs/LaserScan` | `lidar_node` | `Nav2` | Detección de obstáculos. |
| `/odometry/filtered` *(Fase 5)* | `nav_msgs/Odometry` | `ekf_node` | `Nav2`, `mission_manager_node` | Pose fusionada GPS + IMU. |

---

## 3. Catálogo de Servicios y Acciones

### Servicios (`*.srv`)
| Servicio | Tipo | Servidor | Propósito |
| :--- | :--- | :--- | :--- |
| `/propulsion/arm` | `std_srvs/SetBool` | `propulsion_node` | Armar / desarmar ESCs manualmente. |
| `/propulsion/estop` | `std_srvs/Trigger` | `propulsion_node` | Parada de emergencia inmediata (bloquea movimiento hasta rearme). |
| `/mission/set_mode` | `nahumbot_interfaces/SetMissionMode` | `mission_manager_node` | Cambiar modo (`IDLE`, `MANUAL`, `WAYPOINT`, `AUTONOMOUS_TRASH`, `RETURN_HOME`, `ESTOP`). |
| `/mission/set_waypoints` | `nahumbot_interfaces/SetWaypoints` | `mission_manager_node` | Cargar destino único o ruta de patrullaje. |
| `/collector/set_manual` | `std_srvs/SetBool` *(o custom)* | `collector_node` | Activar/desactivar recolección manual para pruebas. |
| `/vision/set_detector_enabled` | `std_srvs/SetBool` | `trash_detector_node` | Pausar/reanudar inferencia para ahorrar CPU cuando está en modo manual. |

### Acciones (`*.action`)
| Acción | Tipo | Servidor | Cliente | Propósito |
| :--- | :--- | :--- | :--- | :--- |
| `/collector/collect` | `nahumbot_interfaces/CollectTrash` | `collector_node` | `mission_manager_node` | Ejecuta secuencia de recolección con feedback y soporte de cancelación. |

---

## 4. Convención de Conversión `/cmd_vel` → Motores Diferenciales

En `propulsion_node`, el mensaje `geometry_msgs/Twist` se interpreta con las convenciones estándar de ROS 2 (REP-103):
- `linear.x` en `[-1.0, +1.0]`: `+` avanza hacia proa, `-` retrocede.
- `angular.z` en `[-1.0, +1.0]`: `+` gira en sentido antihorario (izquierda / babor), `-` gira en sentido horario (derecha / estribor).

Mezcla diferencial normalizada:
```python
left  = clamp(linear_x - angular_z, -1.0, 1.0)
right = clamp(linear_x + angular_z, -1.0, 1.0)

pulse_left_us  = 1500 + int(round(left  * 500 * speed_scale))
pulse_right_us = 1500 + int(round(right * 500 * speed_scale))
```
> Si en pruebas físicas un motor gira invertido, corregir mediante parámetro ROS (`invert_left` / `invert_right`) o intercambiando dos cables de fase del motor brushless.

---

## 5. Máquina de Estados del `mission_manager_node`

```text
            ┌──────────┐
            │   IDLE   │
            └────┬─────┘
        ┌────────┼───────────┐
        ▼        ▼           ▼
   ┌────────┐ ┌──────┐ ┌──────────────────┐
   │ MANUAL │ │ESTOP │ │ AUTONOMOUS_TRASH │
   └────────┘ └──────┘ └────────┬─────────┘
                                │
                 ┌──────────────▼──────────────┐
                 │       PATROL_WAYPOINTS      │◄─────────┐
                 └──────────────┬──────────────┘          │
                 basura detectada                         │ recolección OK
                 (N frames seguidos)                      │ y cesta no llena
                                ▼                         │
                 ┌─────────────────────────────┐          │
                 │       APPROACH_TRASH        │          │
                 └──────────────┬──────────────┘          │
                  en rango de captura                     │
                                ▼                         │
                 ┌─────────────────────────────┐          │
                 │           COLLECT           ├──────────┘
                 └──────────────┬──────────────┘
                        cesta llena / batería baja
                                ▼
                 ┌─────────────────────────────┐
                 │         RETURN_HOME         │
                 └─────────────────────────────┘
```
*Regla de seguridad:* Desde **cualquier** estado se puede pasar inmediatamente a `ESTOP` o a `MANUAL` (si el operador toma el control).

---

## 6. Mapeo de Código Legacy (`src/`) → ROS 2 (`ros2_ws/src/`)

| Archivo Legacy Actual | Destino en ROS 2 | Acción |
| :--- | :--- | :--- |
| `src/motor/brushless_movement.py` | `nahumbot_propulsion` | Refactorizar a clase driver (`BrushlessController`) sin inicialización global en `import`, envuelta por `propulsion_node`. |
| `src/camera/main.py` | `nahumbot_vision` | Reutilizar `_Picamera2Capture` y `_OpenCVCapture` dentro de `camera_node`. |
| `src/motor/ball_follower.py` | `nahumbot_vision` | Dividir en `trash_detector_node` (solo detección) y `visual_servoing_node` (solo cálculo de `/cmd_vel_vision`). |
| `src/gps/arduino_gps.py` | `nahumbot_localization` | Reutilizar lógica `gpsd` + NMEA serial dentro de `gps_node`. |
| `src/gps/trajectory_logger.py` | `nahumbot_localization` | Envolver en `trajectory_logger_node` suscrito a `/gps/fix`. |
| `src/server/map_mode.py` | `nahumbot_mission` | Reutilizar fórmulas Haversine/bearing en `waypoint_nav_node` (sin `sleep` bloqueante). |
| `src/server/main.py` | `nahumbot_bridge` + `nahumbot_mission` | Separar: el estado y control pasan a `mission_manager_node`; FastAPI queda como `web_bridge_node` delgado. |
| `src/run.py` + `src/constants.py` | `nahumbot_bringup` | Reemplazar flags CLI y variables globales por archivos `.launch.py` y parámetros YAML. |
| `src/waterbomb/waterbomb.py` y `src/arduino/main.py` | `nahumbot_collector` *(opcional legado)* | Mantener solo si se conserva la medición de calidad de agua; el nuevo recolector de plástico vive en `collector_node`. |

---

## 7. Árbol de Transformaciones (TF2)

```text
map (Fase 5, robot_localization)
 └── odom (Fase 5, EKF)
      └── base_link (centro geométrico del USV, eje X hacia proa, Y hacia babor, Z hacia arriba)
           ├── gps_link     (posición física de la antena GPS)
           ├── camera_link  (posición y ángulo de inclinación de la cámara)
           ├── imu_link     (Fase 5)
           └── lidar_link   (Fase 5)
```
