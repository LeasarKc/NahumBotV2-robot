# Instrucciones para el Usuario (Ejecución en PC y Raspberry Pi 5)

Este documento reúne los **comandos exactos** que debes ejecutar manualmente (en tu PC de desarrollo o en la Raspberry Pi 5) cada vez que se termina un bloque de implementación.

> **Regla para agentes:** Cada vez que implementes cambios que requieran compilación, pruebas en la Raspberry Pi 5 o configuración del sistema operativo, **debes agregar o actualizar la sección correspondiente aquí** con comandos listos para copiar y pegar, y marcarlos como `[x]` cuando el usuario confirme el resultado.

---

## Flujo rápido de sincronización (PC → Raspberry Pi 5)

Cada vez que un agente termine cambios en este PC:
1. En el PC (dentro de `NahumBotV2-robot`): `git add .` → `git commit -m "..."` → `git push`
2. En la Raspberry Pi 5:
   ```bash
   cd ~/Desktop/NahumBotV2-robot
   git pull
   ```

---

## Fase 0 — Entorno Docker y Compilación Base ✅

- [x] Construir imagen Docker y verificar compilación inicial:
  ```bash
  cd ~/Desktop/NahumBotV2-robot/docker
  docker compose build
  docker compose run --rm nahumbot_ros2
  ```
- [x] Dentro del contenedor:
  ```bash
  colcon build --symlink-install
  source install/setup.bash
  ros2 pkg list | grep nahumbot
  ```
  *(Verificado el 2026-12-10: 9 paquetes compilados en 11.2s.)*

---

## Fase 1 — Pruebas de Propulsión (`propulsion_node`) + `twist_mux` + Puente Web ✅

### Paso 1: Sincronizar y compilar en la Raspberry Pi 5
- [x] Hacer `git push` desde el PC y `git pull` en la Pi 5.
- [x] Entrar al contenedor ROS 2:
  ```bash
  cd ~/Desktop/NahumBotV2-robot/docker
  docker compose run --rm nahumbot_ros2
  ```
- [x] Compilar el workspace y verificar el nuevo mensaje `PropulsionStatus`:
  ```bash
  colcon build --symlink-install
  source install/setup.bash
  ros2 interface show nahumbot_interfaces/msg/PropulsionStatus
  ```
  *Resultado esperado:* debe mostrar los campos `pulse_left_us`, `pulse_right_us`, `armed`, `estop`, `use_sim`, `watchdog_triggered`, `backend`.

### Paso 2: Prueba A — Modo Simulación (sin activar GPIO/ESCs)
- [x] Dentro del contenedor, lanzar el sistema en simulación:
  ```bash
  ros2 launch nahumbot_bringup bringup_manual.launch.py use_sim:=true
  ```
- [x] Desde tu PC (navegador), abrir Swagger en `http://<IP-DE-LA-PI>:8050/docs` (o usar tu frontend actual) y probar:
  1. `POST /control-robot` con `{"action": "forward", "speed": 30}`
  2. `GET /current-status` → verificar `pulse_left_us: 1650`, `pulse_right_us: 1650`, `armed: true`, `backend: "sim"`
  3. `POST /control-robot` con `{"action": "turn_left", "speed": 30}` → verificar `pulse_left_us: 1500`, `pulse_right_us: 1650`
  4. `POST /control-robot` con `{"action": "stop"}` → verificar `1500 / 1500`
  5. `POST /estop` → verificar `estop: true`, `armed: false` y que `forward` ya no mueve los pulsos hasta llamar a `POST /arm` con `{"arm": true}`.
- [x] *(Opcional, en otra terminal de la Pi)* Ver telemetría ROS 2 en vivo:
  ```bash
  docker ps   # copiar el nombre del contenedor activo
  docker exec -it <NOMBRE_CONTENEDOR> bash
  ros2 topic echo /propulsion/status
  ```
- [x] Detener el launch con `Ctrl+C`.

### Paso 3: Prueba B — Hardware Real en Banco
> ⚠️ **SEGURIDAD:** **Retira siempre las hélices** antes de hacer pruebas en banco.

- [x] Dentro del contenedor, lanzar con hardware real y potencia limitada al 35%:
  ```bash
  ros2 launch nahumbot_bringup bringup_manual.launch.py use_sim:=false max_speed_pct:=35.0
  ```
- [x] Verificar en los logs:
  - Backend detectado (`hw_pwm` o `lgpio`) y armado de `2.0 s` en `1500 µs` (los ESC deben emitir sus pitidos de armado).
- [x] Probar desde Swagger o tu frontend:
  - `forward` (velocidad 25–30), `backward`, `turn_left`, `turn_right` y `stop`.
  - Confirmar si ambos motores giran en el sentido esperado (si uno gira al revés, anotar cuál para configurar `invert_left` o `invert_right`).
  - Presionar `Ctrl+C` y verificar que ambos motores vuelven inmediatamente a neutro (`1500 µs`).

*(Fase 1 verificada el 2026-12-16 en simulación y con motores reales.)*

---

## Preparación para Fase 2 — Verificación de Hardware en Raspberry Pi 5 ✅

- [x] Habilitar bus I2C en el host de la Raspberry Pi 5 (`i2cdetect -y 1` responde).
- [x] Revisar dispositivos (`/dev/serial0 -> ttyAMA0`, `/dev/video*` presentes, `gpsd` inactivo; BerryGPS-IMU aún sin conectar en I2C-1 al momento de la prueba).

---

## Fase 2 — Pruebas de Cámara, GPS, IMU (BerryGPS-IMU) y TF2 ⏳

### Paso 1: Sincronizar y compilar en la Raspberry Pi 5
- [ ] Hacer `git push` desde el PC y `git pull` en la Pi 5.
- [ ] Entrar al contenedor ROS 2:
  ```bash
  cd ~/Desktop/NahumBotV2-robot/docker
  docker compose run --rm nahumbot_ros2
  ```
- [ ] Compilar y recargar el entorno (**no olvidar `source install/setup.bash`**):
  ```bash
  colcon build --symlink-install
  source install/setup.bash
  ```

### Paso 2: Prueba A — Todo en Simulación (`use_sim:=true`) ✅
- [x] Lanzar el stack completo de Fase 2 en simulación (`bringup_sensors.launch.py use_sim:=true`) y verificar cámara, GPS/IMU y controles en el frontend.

### Paso 3: Prueba B — Sensores Reales en la Raspberry Pi 5 (Cámara CSI `ov64a40` + BerryGPS-IMU) ⏳
> ⚠️ **SEGURIDAD:** Si los motores siguen conectados, **retira las hélices** antes de usar `use_sim:=false`.

1. **Deshabilitar la consola serial sobre `/dev/serial0` (arregla `$GNTXT More than 100 frame errors` del GPS):**
   ```bash
   sudo raspi-config
   # Interface Options -> Serial Port
   #   "Would you like a login shell to be accessible over serial?" -> NO
   #   "Would you like the serial port hardware to be enabled?"     -> YES
   # Finish -> Reboot
   ```
2. **Verificar pines I2C del BerryGPS-IMU** (si está con cables Dupont, conectar también **Pin 3 = GPIO 2 / SDA** y **Pin 5 = GPIO 3 / SCL** además de 3.3V/GND/TX/RX) y comprobar en el host:
   ```bash
   i2cdetect -y 1
   ```
3. **Lanzar el puente de cámara CSI en el host de la Pi 5** (en una terminal fuera de Docker, déjala corriendo):
   ```bash
   cd ~/Desktop/NahumBotV2-robot
   git pull
   python3 docker/host_camera_stream.py --width 640 --height 480 --fps 15
   ```
   *(Debe imprimir: `Host Camera MJPEG activo -> http://127.0.0.1:8081/stream.mjpg`.)*
4. **En otra terminal de la Pi 5, entrar al contenedor Docker y lanzar Fase 2 real:**
   ```bash
   cd ~/Desktop/NahumBotV2-robot/docker
   docker compose run --rm nahumbot_ros2
   ```
   Dentro del contenedor:
   ```bash
   ros2 launch nahumbot_bringup bringup_sensors.launch.py use_sim:=false max_speed_pct:=35.0
   ```
   *(Al haberse instalado con `--symlink-install`, no hace falta volver a correr `colcon build`.)*
- [x] Verificar en los logs que `camera_node` imprime `Cámara conectada al puente MJPEG del host`, que `propulsion_node` arma con `hw_pwm`, que `gps_node` conecta a `gpsd`, y que la cámara real `ov64a40` se ve en el frontend.
- [ ] *(Pendiente)* Probar fix satelital del GPS al aire libre, diagnosticar/reemplazar IMU del **BerryGPS-IMU v4** (no responde en `i2c-1`) y generar el diagrama TF2 (`ros2 run tf2_tools view_frames`).

---

## Fase 5 (Adelantada) — Integración y Visualización de LiDAR 2D (`/scan`) ✅

### Paso 1: Probar el visor Radar 2D en simulación (`lidar_sim_node`) ✅
- [x] Recompilar workspace (`colcon build --symlink-install`), probar `lidar_sim_node` y verificar radar 2D en el frontend.

### Paso 2: Conectar y comparar los LiDAR físicos (**LDROBOT STL-19P / LD19** vs **FHL-LD20**) ✅
- [x] Probados y validados ambos modelos por USB con `lidar_test.launch.py` y el visor **"Solo LiDAR"** en el frontend (2026-12-17).
- [x] Decisión preliminar: preferencia por **LDROBOT STL-19P (LD19)** por mayor alcance (`12 m`) y formato más compacto (`Casi Seguro`).
- [ ] *(Cuando se monte definitivamente en el casco)* Medir coordenadas físicas de `lidar_link` en `nahumbot.urdf.xacro` y ajustar `angle_offset_deg` si aplica.

---

## Fase 3 — Pruebas de Visión IA (HSV / YOLO), Seguimiento Visual y Recolección ⏳

### Paso 1: Sincronizar y compilar las nuevas interfaces y nodos
- [ ] Hacer `git push` desde el PC en `NahumBotV2-robot` y `git pull` en la Raspberry Pi 5.
- [ ] Entrar al contenedor ROS 2, compilar y recargar entorno (**obligatorio `source install/setup.bash`** por los nuevos `.msg`/`.action`):
  ```bash
  cd ~/Desktop/NahumBotV2-robot/docker
  docker compose run --rm nahumbot_ros2
  # Dentro del contenedor:
  colcon build --symlink-install
  source install/setup.bash
  ```

### Paso 2: Prueba A — Simulación completa (HSV + Etiquetas en Frontend + Compuerta + Seguimiento)
- [ ] Dentro del contenedor, lanzar Fase 3 en simulación:
  ```bash
  ros2 launch nahumbot_bringup bringup_phase3.launch.py use_sim:=true detector_backend:=hsv
  ```
- [ ] Reiniciar `NahumBotV2-node-backend` y `NahumBotV2-frontend` en tu PC y comprobar:
  1. En **Cámara y Visión IA**: debe verse el círculo verde simulado **encerrado en un bounding box** con etiqueta `green_target`, distancia estimada y latencia `ms`. Probar el botón **Etiquetas IA: ON/OFF**.
  2. En **Recolección y Seguimiento Visual**: probar **Abrir**, **Cerrar**, **Recolectar (Action)** (debe pasar por `OPENING -> COLLECTING -> CLOSED` e incrementar el contador `Recolectadas`).
  3. Activar **Seguimiento IA: ON** y observar en la barra de propulsión cómo cambian los pulsos `Izq / Der` siguiendo automáticamente el círculo verde (y cómo un comando manual sigue teniendo prioridad vía `twist_mux`).

### Paso 3: Prueba B — Probar con un modelo YOLO real (`yolo11n.pt`) y cámara real `ov64a40`
- [ ] *(Opción 1 — En la propia Pi 5 dentro del contenedor Docker para probar el flujo rápido en CPU)*:
  ```bash
  pip3 install --break-system-packages ultralytics
  # En el host de la Pi 5 tener corriendo: python3 docker/host_camera_stream.py --width 640 --height 480 --fps 15
  # Dentro del contenedor Docker:
  ros2 launch nahumbot_bringup bringup_phase3.launch.py use_sim:=false max_speed_pct:=35.0 detector_backend:=yolo model_path:=yolo11n.pt target_classes:=""
  ```
  *(La primera vez descarga automáticamente `yolo11n.pt` ~6 MB; con `target_classes:=""` detectará botellas, personas, celulares, tazas, etc. Para filtrar solo botellas usa `target_classes:=bottle`.)*
- [ ] *(Opción 2 — Con **Jetson Orin Nano** en red local como acelerador)*:
  1. En la **Pi 5**: lanzar con `enable_detector:=false` (la Pi solo publica `/camera/image_raw/compressed` y recibe `/vision/debug_image` + `/vision/detections`):
     ```bash
     ros2 launch nahumbot_bringup bringup_phase3.launch.py use_sim:=false enable_detector:=false
     ```
  2. En la **Jetson Orin Nano** (misma red local y `export ROS_DOMAIN_ID=42`), correr solo `trash_detector_node` con `backend:=yolo` y `model_path:=yolo11n.pt`:
     ```bash
     export ROS_DOMAIN_ID=42
     ros2 run nahumbot_vision trash_detector_node --ros-args -p backend:=yolo -p model_path:=yolo11n.pt -p target_classes:=""
     ```
  3. Al instante verás las cajas etiquetadas calculadas por la Jetson apareciendo en el frontend conectado a la Pi 5.
