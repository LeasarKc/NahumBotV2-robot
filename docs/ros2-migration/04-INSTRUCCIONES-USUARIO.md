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

## Fase 1 — Pruebas de Propulsión (`propulsion_node`) + `twist_mux` + Puente Web ⏳

### Paso 1: Sincronizar y compilar en la Raspberry Pi 5
- [ ] Hacer `git push` desde el PC y `git pull` en la Pi 5.
- [ ] Entrar al contenedor ROS 2:
  ```bash
  cd ~/Desktop/NahumBotV2-robot/docker
  docker compose run --rm nahumbot_ros2
  ```
- [ ] Compilar el workspace y verificar el nuevo mensaje `PropulsionStatus`:
  ```bash
  colcon build --symlink-install
  source install/setup.bash
  ros2 interface show nahumbot_interfaces/msg/PropulsionStatus
  ```
  *Resultado esperado:* debe mostrar los campos `pulse_left_us`, `pulse_right_us`, `armed`, `estop`, `use_sim`, `watchdog_triggered`, `backend`.

### Paso 2: Prueba A — Modo Simulación (sin activar GPIO/ESCs)
- [ ] Dentro del contenedor, lanzar el sistema en simulación:
  ```bash
  ros2 launch nahumbot_bringup bringup_manual.launch.py use_sim:=true
  ```
- [ ] Desde tu PC (navegador), abrir Swagger en `http://<IP-DE-LA-PI>:8050/docs` (o usar tu frontend actual) y probar:
  1. `POST /control-robot` con `{"action": "forward", "speed": 30}`
  2. `GET /current-status` → verificar `pulse_left_us: 1650`, `pulse_right_us: 1650`, `armed: true`, `backend: "sim"`
  3. `POST /control-robot` con `{"action": "turn_left", "speed": 30}` → verificar `pulse_left_us: 1500`, `pulse_right_us: 1650`
  4. `POST /control-robot` con `{"action": "stop"}` → verificar `1500 / 1500`
  5. `POST /estop` → verificar `estop: true`, `armed: false` y que `forward` ya no mueve los pulsos hasta llamar a `POST /arm` con `{"arm": true}`.
- [ ] *(Opcional, en otra terminal de la Pi)* Ver telemetría ROS 2 en vivo:
  ```bash
  docker ps   # copiar el nombre del contenedor activo
  docker exec -it <NOMBRE_CONTENEDOR> bash
  ros2 topic echo /propulsion/status
  ```
- [ ] Detener el launch con `Ctrl+C`.

### Paso 3: Prueba B — Hardware Real en Banco
> ⚠️ **SEGURIDAD:** **Retira siempre las hélices** antes de hacer pruebas en banco.

- [ ] Dentro del contenedor, lanzar con hardware real y potencia limitada al 35%:
  ```bash
  ros2 launch nahumbot_bringup bringup_manual.launch.py use_sim:=false max_speed_pct:=35.0
  ```
- [ ] Verificar en los logs:
  - Backend detectado (`hw_pwm` o `lgpio`) y armado de `2.0 s` en `1500 µs` (los ESC deben emitir sus pitidos de armado).
- [ ] Probar desde Swagger o tu frontend:
  - `forward` (velocidad 25–30), `backward`, `turn_left`, `turn_right` y `stop`.
  - Confirmar si ambos motores giran en el sentido esperado (si uno gira al revés, anotar cuál para configurar `invert_left` o `invert_right`).
  - Presionar `Ctrl+C` y verificar que ambos motores vuelven inmediatamente a neutro (`1500 µs`).

---

## Preparación para Fase 2 (Aún no ejecutar — referencia futura)

- [ ] Habilitar bus I2C en el host de la Raspberry Pi 5 para el **OzzMaker BerryGPS-IMU**:
  ```bash
  sudo raspi-config
  # Interface Options -> I2C -> Enable -> Finish -> Reboot
  ```
- [ ] Tras reiniciar, verificar qué chips detecta el BerryGPS-IMU:
  ```bash
  i2cdetect -y 1
  ```
  *(Compartir la tabla de direcciones I2C para escribir el driver exacto de `imu_node` en Fase 2.)*
