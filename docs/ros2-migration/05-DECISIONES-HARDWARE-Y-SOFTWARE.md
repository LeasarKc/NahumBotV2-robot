# Decisiones de Hardware y Software (IA) — NahumBotV2

Este documento registra el **hardware específico** y las **opciones de software / modelos de IA** evaluados para cada módulo del USV, resaltando la opción elegida y el nivel de certeza con el que formará parte de la construcción final.

### Niveles de Certeza
- 🟢 **Definitivo:** Confirmado, validado y fijado para la construcción final.
- 🟡 **Casi Seguro:** Probado o fuertemente preferido; muy probable que sea la elección final salvo imprevisto.
- 🔵 **Considerado:** En evaluación o con puerta abierta; aún sin decisión final.

---

## 1. Cómputo Principal y Plataforma Software

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **Computador principal embarcado** | 1. **Raspberry Pi 5** (Raspberry Pi OS / Debian Trixie) | **Raspberry Pi 5** | 🟢 **Definitivo** | Probada con PWM hardware RP1, cámara CSI, GPS y LiDAR. |
| **Middleware robótico y entorno** | 1. **ROS 2 Lyrical (`ros:lyrical-ros-core`) en Docker** (`network_mode: host`, `ROS_DOMAIN_ID=42`)<br>2. Ubuntu 24.04 nativo con ROS 2 Jazzy | **ROS 2 Lyrical en Docker** | 🟢 **Definitivo** | Compilación y ejecución validadas en la Pi 5 sin tocar el SO host. |
| **Interfaz de operador** | 1. **Stack actual adaptado a ROS 2** (`web_bridge_node` + `NahumBotV2-node-backend` + `NahumBotV2-frontend`)<br>2. Foxglove Studio / `rosbridge_suite` | **Stack web propio + `web_bridge_node`** | 🟡 **Casi Seguro** | Ya integrado con control manual, E-STOP, cámara, GPS y radar LiDAR 2D. |

---

## 2. Módulo de Movimiento (`nahumbot_propulsion`)

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **Propulsión (motores)** | 1. **2× Motores Brushless F2838 350KV** *(heredados del proyecto anterior)* | **2× F2838 350KV** | 🟢 **Definitivo** | Validados en Fase 1 con mezcla diferencial `/cmd_vel`. |
| **Controladores de motor (ESC)** | 1. **2× RCEP 30A Defiant** (ESC bidireccionales RC, `1000–1500–2000 µs` @ 50 Hz, *heredados del proyecto anterior*) | **2× RCEP 30A Defiant** | 🟢 **Definitivo** | Armado `2.0s` en `1500 µs`, pausa por neutro en reversa, watchdog `0.75s`. |
| **Generación de señal PWM** | 1. **PWM Hardware RP1 (`/sys/class/pwm/pwmchip0`: GPIO 18=`pwm2`, GPIO 13=`pwm1`)**<br>2. Software PWM con `lgpio.tx_servo` (fallback) | **PWM Hardware RP1** (con fallback `lgpio`) | 🟢 **Definitivo** | Validado en banco sin jitter. |
| **Batería (alimentación de motores)** | 1. **Ovonic Car LiPo 5200mAh 80C 3S1P 11.1V (57.72 Wh)**<br>2. Ovonic Car LiPo 6200mAh 50C 2S1P 7.4V (45.88 Wh) | **Ovonic LiPo 5200mAh 80C 3S1P 11.1V** | 🟡 **Casi Seguro** | Mayor voltaje (3S) y mayor energía útil (57.72 Wh) frente a la opción 2S. Pendiente evaluar sensor de voltaje (`/battery/state`). |

---

## 3. Módulo de Localización y Mapeo (`nahumbot_localization`)

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **LiDAR 2D (evasión y SLAM)** | 1. **Youyeetoo / LDROBOT STL-19P (serie LD19/LD06)** — DTOF 360°, 12m, 10 Hz, compacto, USB-Serial `230400 baud`<br>2. Youyeetoo / LDROBOT FHL-LD20 — DTOF 360°, 8m, 6 Hz, USB-Serial `230400 baud` | **LDROBOT STL-19P (LD19/LD06)** | 🟡 **Casi Seguro** | Ambos probados y validados con `ldlidar_node.py` y `LidarView.tsx` (2026-12-17). Se prefiere STL-19P por mayor alcance y menor tamaño. |
| **GPS** | 1. **OzzMaker BerryGPS-IMU v4** (chip u-blox CAM-M8Q vía UART `/dev/serial0` + `gpsd`)<br>2. **Beitian GNSS** | **OzzMaker BerryGPS-IMU v4** | 🟡 **Casi Seguro** | GPS operativo vía `gpsd`/`cgps` (pendiente prueba en exterior con antena). Beitian GNSS queda como alternativa. |
| **IMU / Brújula (magnetómetro)** | 1. IMU integrado en **OzzMaker BerryGPS-IMU v4** (`LSM6DSL` + `LIS3MDL` en I2C-1) | *(Pendiente diagnóstico del BerryGPS-IMU v4)* | 🔵 **Considerado** | Actualmente `i2cdetect -y 1` no detecta los chips I2C del BerryGPS-IMU v4 (posible daño físico por caída). Sin alternativa concreta aún hasta confirmar diagnóstico. |
| **Sensor de profundidad (calado)** | 1. *(Sin modelo específico aún; interfaz prevista en `/depth/range`)* | *(Sin definir)* | 🔵 **Considerado** | Puerta abierta en arquitectura (`depth_link` en URDF y tópico `/depth/range`), aún no confirmado. |

---

## 4. Módulo de Visión e Inteligencia Artificial (`nahumbot_vision`)

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **Cámara frontal** | 1. **Cámara CSI `ov64a40` (64MP)** en puerto `CAM/DISP 1` (vía `Picamera2` + puente MJPEG `docker/host_camera_stream.py`) | **Cámara CSI `ov64a40`** | 🟢 **Definitivo** | Probada y validada en vivo dentro de ROS 2 y en el frontend (2026-12-16). |
| **Hardware de aceleración IA** | 1. **Raspberry Pi AI HAT+ (Hailo-8L, 13 TOPS)** sobre la propia Raspberry Pi 5<br>2. **NVIDIA Jetson Orin Nano** (embarcada en el USV, conectada a la Pi 5 por red local con el mismo `ROS_DOMAIN_ID`) | *(Sin decisión final aún)* | 🔵 **Considerado** | La arquitectura ROS 2 (`/vision/detections`) soporta ambas opciones sin cambiar contratos. *(Nota: considerar compatibilidad de compilación de RT-DETR en Hailo vs TensorRT en Jetson Orin Nano al elegir.)* |
| **Modelos de IA (detección de basura/botellas)** | 1. **YOLO11m**<br>2. **YOLO11s**<br>3. **RT-DETR-X**<br>4. **RT-DETR-L** | *(Sin preferencia aún — en evaluación comparativa)* | 🔵 **Considerado** | Se hará *fine-tuning* individual de cada uno de los 4 modelos con **3 datasets** (12 versiones en total) para comparar precisión y velocidad en el hardware elegido:<br>• **FloatinWaste-I**<br>• **FloW-IMG**<br>• **Floating Marine Litter (SEANOE)** |

---

## 5. Módulo de Recolección (`nahumbot_collector`)

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **Mecanismo recolector** | 1. **Compuerta frontal accionada con servos** *(idea preliminar; sin diseño ni componentes seleccionados aún)* | *(Sin definir)* | 🔵 **Considerado** | `collector_node` usará contrato abstracto (`CollectTrash.action` + `/collector/set_gate`) para no acoplar la misión al diseño mecánico final. |
| **Actuadores / Servos** | *(Sin opciones definidas aún)* | *(Sin definir)* | 🔵 **Considerado** | Pendiente de diseño mecánico. |
| **Confirmación de captura (conteo de botellas)** | 1. **Conteo lógico** al completar la acción `COLLECT`<br>2. Sensor de presencia en entrada/cesta (futuro opcional) | **Conteo lógico** (con campo opcional `capture_confirmed` abierto) | 🟡 **Casi Seguro** | Se iniciará con conteo lógico; el mensaje dejará la puerta abierta a sensor físico futuro. |

---

## 6. Módulo de Misión y Navegación (`nahumbot_mission`)

| Componente | Opciones Evaluadas | Elección Actual | Certeza | Notas Técnicas |
| :--- | :--- | :--- | :---: | :--- |
| **Coordinador de misión** | 1. **Máquina de Estados Finitos (FSM)** en Python (`mission_manager_node`)<br>2. Behavior Tree (`py_trees_ros` / `BehaviorTree.CPP`) | **FSM en Python** (`mission_manager_node`) | 🟡 **Casi Seguro** | Ciclo: `HOME → patrullar → recoger hasta X botellas → RETURN_HOME → WAIT_FOR_UNLOAD (descarga manual) → repetir hasta parada`. |
| **Arbitraje de velocidad** | 1. **`twist_mux`** (paquete oficial ROS 2) | **`twist_mux`** | 🟢 **Definitivo** | Ya integrado y validado (`estop > manual > vision > nav`). |
| **SLAM y navegación con obstáculos** | 1. **`slam_toolbox` + `robot_localization` + `Nav2`** | **`slam_toolbox` + `robot_localization` + `Nav2`** | 🟡 **Casi Seguro** | Se integrará sobre `/scan` (STL-19P), `/gps/fix` y `/imu/data`. |

---

## 7. Descartados del Proyecto (Heredado de Calidad de Agua)

- ❌ **Sensores de calidad de agua (Arduino `/dev/serial0`: TDS, turbidez, pH, DS18B20, UV)** — Descartado de ROS 2.
- ❌ **Bombas de agua de muestreo (relés GPIO 23/24)** — Descartado de ROS 2.
