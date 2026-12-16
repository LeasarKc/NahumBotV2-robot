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

### Paso 2: Prueba A — Todo en Simulación (`use_sim:=true`)
- [ ] Lanzar el stack completo de Fase 2 en simulación:
  ```bash
  ros2 launch nahumbot_bringup bringup_sensors.launch.py use_sim:=true
  ```
- [ ] Abrir tu **frontend actual** (o Swagger en `http://<IP-DE-LA-PI>:8050/docs`) y comprobar:
  1. Que el stream de cámara (`/socket-camera`) muestra la imagen simulada con el reloj y el círculo verde en movimiento.
  2. Que el mapa/ubicación (`/current-location`) recibe coordenadas simuladas y orientación (`orientation_source: "imu"`).
  3. Que `GET /current-status` muestra `"has_camera": true`, `"has_gps": true`, `"has_imu": true`.
- [ ] *(En otra terminal dentro del contenedor con `docker exec -it <CONTENEDOR> bash`)* Verificar frecuencias y árbol TF2:
  ```bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 topic hz /camera/image_raw/compressed /gps/fix /imu/data
  ros2 run tf2_tools view_frames
  ```
  *Resultado esperado:* genera un PDF `frames_*.pdf` con `base_link` → `gps_link`, `imu_link`, `camera_link`, `lidar_link`, `depth_link`.

### Paso 3: Prueba B — Sensores Reales en la Raspberry Pi 5
> ⚠️ **SEGURIDAD:** Si los motores siguen conectados, **retira las hélices** antes de usar `use_sim:=false`.

- [ ] Si tienes el **BerryGPS-IMU** conectado por header GPIO, comprueba primero en el host que aparezca en `i2cdetect -y 1` (direcciones típicas `0x1c`/`0x1e` y `0x6a`/`0x6b`). Si usas `gpsd`, asegúrate de iniciarlo en el host (`sudo systemctl start gpsd`).
- [ ] Dentro del contenedor, lanzar con hardware real:
  ```bash
  ros2 launch nahumbot_bringup bringup_sensors.launch.py use_sim:=false max_speed_pct:=35.0
  ```
- [ ] Verificar en los logs qué detectó cada nodo (`camera_node`, `gps_node`, `imu_node`) y probar cámara + GPS + orientación en tu interfaz.
