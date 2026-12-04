from typing import Union
import asyncio

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import Response

from fastapi.testclient import TestClient
from geojson import Point
from pydantic import BaseModel
from gps.arduino_gps import close_gps_serial, read_gps_from_serial
from gps.trajectory_logger import TrajectoryLogger, read_trajectory_csv
from camera.main import get_image, init_camera
from constants import (
    disable_arduino,
    disable_camera,
    disable_gps,
    disable_motors,
    disable_waterbomb,
    is_simulation_mode,
    log_trajectory,
    simulate_gps,
    simulated_base64_image,
    trajectory_log_file,
)
from motor.brushless_movement import (
    backward,
    forward,
    get_motor_state,
    stop,
    turn_left,
    turn_right,
)
from motor.ball_follower import dogStep
from server.map_mode import calculate_distance, calculate_bearing
import random
import cv2
import json
from arduino.main import ArduinoSensorInterface
from waterbomb.waterbomb import bomb_mode_empty, bomb_mode_fill, bomb_mode_none

app = FastAPI()

if disable_camera:
    camera = None
    print("Módulo de cámara desactivado (--no-camera).")
else:
    camera = init_camera()

arduino = ArduinoSensorInterface()
trajectory_logger = (
    TrajectoryLogger(
        reader_fn=read_gps_from_serial,
        file_path=trajectory_log_file,
        interval_seconds=1.0,
    )
    if (log_trajectory and not disable_gps)
    else None
)
if log_trajectory and disable_gps:
    print("Advertencia: --log-trajectory ignorado porque el GPS está desactivado (--no-gps).")

print(
    "Estado de módulos -> "
    f"simulación={'ON' if is_simulation_mode else 'OFF'} | "
    f"motors={'OFF' if disable_motors else 'ON'} | "
    f"gps={'OFF' if disable_gps else ('SIM' if (is_simulation_mode or simulate_gps) else 'ON')} | "
    f"camera={'OFF' if disable_camera else 'ON'} | "
    f"arduino={'OFF' if disable_arduino else 'ON'} | "
    f"waterbomb={'OFF' if disable_waterbomb else 'ON'} | "
    f"log_trajectory={'ON (' + trajectory_log_file + ')' if trajectory_logger else 'OFF'}"
)


class Command(BaseModel):
    action: str

class WaterBombMode(BaseModel):
    mode: str

class CommandSpeed(BaseModel):
    movement_speed: int

class CommandMode(BaseModel):
    movement_mode: str

class CommandChangeTarget(BaseModel):
    data: str # {longitude,latitude} in JSON

@app.get("/")
def read_root():
    return {
        "Hello": "World",
        "simulation_mode": is_simulation_mode,
        "log_trajectory": trajectory_logger is not None,
        "trajectory_log_file": trajectory_log_file if trajectory_logger else None,
        "modules": {
            "motors": not disable_motors,
            "gps": not disable_gps,
            "camera": not disable_camera,
            "arduino": not disable_arduino,
            "waterbomb": not disable_waterbomb,
        },
    }

import threading
import time
import math

# Global variable to control the motor state

running = False
is_shutting_down = False
current_action = "stop"
motor_lock = threading.Lock()
motor_thread = None
aux_thread = None
movement_mode = "control" # control, dog, map, path
movement_speed = 100 # esta es la velocidad teorica a la que podemos ajustar el robot desde el frontend
# haz un objeto para las coordenadas target para pasrlo por referencia a un hilo de ejecusion posteriormente
target_coords = {
    "latitude": 0,
    "longitude": 0
}
bomb_mode = "none"  # Estado inicial de las bombas

target_orientation = 0

current_coords = {
    "latitude": 0,
    "longitude": 0
}
aux_running = False # for de bug porpuses
current_orientation = 0

VALID_CONTROL_ACTIONS = {"forward", "backward", "turn_left", "turn_right", "stop"}


def _apply_control_action(action, speed):
    if action == "forward":
        forward(speed)
    elif action == "backward":
        backward(speed)
    elif action == "turn_left":
        turn_left(speed)
    elif action == "turn_right":
        turn_right(speed)
    else:
        stop_motors()

def dog_control(camera):
    global running
    if camera is None or disable_camera:
        print("Modo dog cancelado: cámara desactivada (--no-camera).")
        stop_motors()
        return

    running = True

    print("running dog_control")
  
    while running:
      print("runnign dog_control")  
      aux = dogStep(camera)
      if (aux == False):
        stop_motors()
        break

def other_threat_to_generate_random_points():
    global target_coords
    global current_coords
    global aux_running
    aux_running = True

    while aux_running:
        target_coords = {
            "latitude": random.uniform(-90, 90),
            "longitude": random.uniform(-180, 180)
        }
        current_coords = {
            "latitude": random.uniform(-90, 90),
            "longitude": random.uniform(-180, 180)
        }
        if (aux_running == False):
            break

def move_in_direction_simulation(current_coords, bearing, distance):
    # Convert bearing to radians
    bearing_rad = math.radians(bearing)
    velocity_in_meters = 5  # 5 m/s velocity in simulation mode

    # Calculate new latitude and longitude in meters
    new_latitude = current_coords["latitude"] + (velocity_in_meters * math.cos(bearing_rad) / 111320)  # 1 degree latitude ~ 111320 meters
    new_longitude = current_coords["longitude"] + (velocity_in_meters * math.sin(bearing_rad) / (111320 * math.cos(math.radians(current_coords["latitude"]))))  # Adjust for longitude
    
    return {
        "latitude": new_latitude,
        "longitude": new_longitude
    }

def mapStep(target_coords, _current_coords, current_orientation):
    global movement_speed
    global current_coords

    distance = calculate_distance(current_coords, target_coords)
    bearing = calculate_bearing(current_coords, target_coords)
    #bearing print
    print("Bearing: ", bearing)

    if distance < 5:  # ESTA ES LA DISTANCIA DE ERROR EN METROSSSSs
        return None

    angle_diff = (bearing - current_orientation + 360) % 360
    if angle_diff > 180:
        angle_diff -= 360

    if abs(angle_diff) > 25:  # Threshold angle in degrees
        if angle_diff > 0:
            turn_right(movement_speed)
        else:
            turn_left(movement_speed)
    else:
        forward(movement_speed)
        if is_simulation_mode:
            # Move in the direction of the current orientation
            current_coords = move_in_direction_simulation(current_coords, current_orientation, movement_speed)

    if (is_simulation_mode):
        current_orientation = bearing

    # Espera interrumpible para poder detener el modo mapa sin esperar los 6s completos
    for _ in range(60):
        if not running:
            break
        time.sleep(0.1)

    return current_orientation

def map_control():
    global running
    global target_coords
    global current_coords
    global current_orientation
    running = True

    print("running map_control")
  
    while running:
      print("runnign map_control")  
      print("---> target", target_coords)
      print("---> current", current_coords)
      print("---> orientation", current_orientation)
      aux = mapStep(target_coords, current_coords, current_orientation)
      if (aux == None):
        stop_motors()
        break
      else:
        if (is_simulation_mode):
            current_orientation = aux

def stop_motors(immediate=False):
    global running, current_action
    running = False
    current_action = "stop"
    stop(immediate=immediate)  # Ensure motors are stopped when exiting

def stop_aux():
    global aux_running
    aux_running = False


def get_current_status():
    global bomb_mode  # Acceder a la variable global bomb_mode
    return {
        "movement_mode": movement_mode,
        "running": running,
        "movement_speed": movement_speed,
        "target_coords": {
            "latitude": target_coords["latitude"],
            "longitude": target_coords["longitude"]
        },
        "bomb_mode": bomb_mode,  # Agregar el estado de las bombas
        "target_orientation": target_orientation,
        "motors": get_motor_state(),
    }

# Example usage in your FastAPI endpoint
@app.get("/current-status")
async def current_status():
    return {
        "status": "success",
        "current_status": get_current_status()
    }

# Change speed endpoint
@app.put("/change-speed")
async def change_speed(command: CommandSpeed):
    global movement_speed
    new_speed = max(0, min(100, command.movement_speed))

    with motor_lock:
        if new_speed != movement_speed:
            movement_speed = new_speed
            print(f"movement_speed actualizado: {movement_speed}")
            if movement_mode == "control" and running and current_action in VALID_CONTROL_ACTIONS and current_action != "stop":
                _apply_control_action(current_action, movement_speed)

    return {
            "status": "success",
            "speed": movement_speed,
            "current_status": get_current_status()
        }

# Change movementMode endpoint
@app.put("/change-mode")
async def change_movement_mode(command: CommandMode):
    global camera
    print("movement_mode")
    print(command)
    global motor_thread
    global aux_thread
    global target_coords
    
    # validate its control, dog or map
    if command.movement_mode not in ["control", "dog", "map", "path"]:
        return {
            "status": "error",
            "message": "Invalid movement mode"
        }

    global movement_mode
    movement_mode = command.movement_mode

    # Stop any ongoing motor control before starting a new one
    with motor_lock:
        if motor_thread is not None and motor_thread.is_alive():
            stop_motors()
            motor_thread.join()  # Wait for the thread to finish
        elif running or current_action != "stop":
            stop_motors()

    if aux_thread is not None and aux_thread.is_alive():
        stop_aux()
        aux_thread.join()  # Wait for the thread to finish

    if (movement_mode == "dog"):
        # Start a new thread to control the motors
        motor_thread = threading.Thread(target=dog_control, args=(camera,))
        motor_thread.start()

    # map mode
    if (movement_mode == "map"):
        # Start a new thread to control the motors
        # Crea unac oordenad alteatoria para que sea el nuevo target
        #target_coords = {
        #    "latitude": random.uniform(-90, 90),
        #    "longitude": random.uniform(-180, 180)
        #}
        motor_thread = threading.Thread(target=map_control)
        motor_thread.start()
        #aux_thread = threading.Thread(target=other_threat_to_generate_random_points)
        #aux_thread.start()

    return {
            "status": "success",
            "mode": movement_mode,
            "current_status": get_current_status()
        }

@app.put("/change-target")
async def change_target(command: CommandChangeTarget):
    print("change_target")
    print(command)

    global target_coords
    new_target = json.loads(command.data)
    target_coords = {
        "latitude": new_target["latitude"],
        "longitude": new_target["longitude"]
    }

    return {
            "status": "success",
            "target_coords": target_coords,
            "current_status": get_current_status()
        }

# Control bot endpoint
@app.post("/control-robot")
async def control_robot(command: Command):
    global motor_thread, running, current_action
    action = command.action.lower().strip()

    with motor_lock:
        if action not in VALID_CONTROL_ACTIONS or action == "stop":
            if motor_thread is not None and motor_thread.is_alive():
                stop_motors()
                motor_thread.join()
            elif running or current_action != "stop":
                stop_motors()
        elif movement_mode == "control":
            # Si ya está ejecutando exactamente la misma acción, evitar detener y reiniciar los ESC
            if running and current_action == action:
                pass
            else:
                if motor_thread is not None and motor_thread.is_alive():
                    stop_motors()
                    motor_thread.join()
                running = True
                current_action = action
                _apply_control_action(action, movement_speed)

    return {
            "status": "success",
            "action": action,
            "current_status": get_current_status()
        }


@app.on_event("startup")
def startup_event():
    if trajectory_logger is not None:
        trajectory_logger.start()


@app.on_event("shutdown")
def shutdown_event():
    global is_shutting_down
    is_shutting_down = True
    if trajectory_logger is not None:
        trajectory_logger.stop()
    stop_motors(immediate=True)
    close_gps_serial()
    if camera is not None:
        try:
            camera.release()
        except Exception:
            pass
    arduino.close()

@app.websocket('/current-location')
async def current_location(websocket: WebSocket):
    global current_coords
    global current_orientation
    await websocket.accept()
    print("Cliente conectado al WebSocket /current-location")

    if disable_gps:
        print("Módulo GPS desactivado (--no-gps): no se enviarán coordenadas.")
        try:
            while not is_shutting_down:
                await websocket.receive_text()
        except (WebSocketDisconnect, asyncio.CancelledError):
            print("Cliente desconectado del WebSocket /current-location")
        return

    waiting_for_fix_logged = False
    try:
        while not is_shutting_down:
            cycle_start = time.monotonic()
            try:
                gps_location = await asyncio.to_thread(read_gps_from_serial)
                if gps_location is not None:
                    waiting_for_fix_logged = False
                    lat = float(gps_location['lat'])
                    lng = float(gps_location['lng'])
                    speed = float(gps_location.get('speed', 0.0) or 0.0)
                    new_orientation = float(
                        gps_location.get('orientation', current_orientation) or 0.0
                    )

                    gps_point = Point((lng, lat))
                    current_coords = {
                        "latitude": lat,
                        "longitude": lng
                    }
                    current_orientation = new_orientation

                    await websocket.send_json({
                        "coordinates": gps_point,
                        "orientation": current_orientation,
                        "speed": speed,
                        "error_m": gps_location.get("error_m"),
                        "fix_mode": gps_location.get("fix_mode"),
                    })
                elif not waiting_for_fix_logged:
                    print("GPS sin fix válido todavía, esperando datos...")
                    waiting_for_fix_logged = True

            except (WebSocketDisconnect, asyncio.CancelledError):
                raise
            except Exception as e:
                print(f"Error inesperado en WebSocket /current-location: {e}")

            elapsed = time.monotonic() - cycle_start
            await asyncio.sleep(max(0.1, 1.0 - elapsed))
    except (WebSocketDisconnect, asyncio.CancelledError):
        print("Cliente desconectado del WebSocket /current-location")



@app.websocket("/socket-camera")
async def websocket_kamavinga(websocket: WebSocket):
    global camera
    await websocket.accept()

    if disable_camera:
        print("Módulo de cámara desactivado (--no-camera): no se enviarán frames.")
        try:
            while not is_shutting_down:
                await websocket.receive_text()
        except (WebSocketDisconnect, asyncio.CancelledError):
            print("Cliente desconectado del WebSocket /socket-camera")
        return

    if camera is None or not camera.isOpened():
        print("Cámara no disponible: WebSocket /socket-camera en espera sin enviar frames.")
        try:
            while not is_shutting_down:
                await websocket.receive_text()
        except (WebSocketDisconnect, asyncio.CancelledError):
            print("Cliente desconectado del WebSocket /socket-camera")
        return

    empty_frame_logged = False
    try:
        while not is_shutting_down:
            image = await asyncio.to_thread(get_image, camera)
            if image:
                empty_frame_logged = False
                await websocket.send_text(image)
                await asyncio.sleep(0.05)  # ~20 FPS máx
            else:
                if not empty_frame_logged:
                    print("Advertencia: la cámara devolvió un frame vacío, reintentando...")
                    empty_frame_logged = True
                await asyncio.sleep(0.5)
    except (WebSocketDisconnect, asyncio.CancelledError):
        print("Cliente desconectado del WebSocket /socket-camera")
    except Exception as e:
        print(f"Error en WebSocket /socket-camera: {e}")                


@app.websocket("/socket-motors")
async def websocket_motors(websocket: WebSocket):
    await websocket.accept()
    print("Cliente conectado al WebSocket /socket-motors")

    if disable_motors:
        await websocket.send_json(get_motor_state())
        try:
            while not is_shutting_down:
                await websocket.receive_text()
        except (WebSocketDisconnect, asyncio.CancelledError):
            print("Cliente desconectado del WebSocket /socket-motors")
        return

    last_sent = None
    try:
        while not is_shutting_down:
            state = get_motor_state()
            if state != last_sent:
                await websocket.send_json(state)
                last_sent = state
            await asyncio.sleep(0.05 if state["ramping"] else 0.15)
    except (WebSocketDisconnect, asyncio.CancelledError):
        print("Cliente desconectado del WebSocket /socket-motors")
    except Exception as e:
        print(f"Error en WebSocket /socket-motors: {e}")


@app.get("/trajectory-log")
async def get_trajectory_log():
    data = await asyncio.to_thread(read_trajectory_csv, trajectory_log_file)
    return {
        "status": "success",
        "logging_active": trajectory_logger is not None,
        **data,
    }


@app.get("/trajectory-log/download")
async def download_trajectory_log():
    data = await asyncio.to_thread(read_trajectory_csv, trajectory_log_file)
    if not data.get("exists"):
        raise HTTPException(
            status_code=404,
            detail=f"Archivo de trayectoria no encontrado ({trajectory_log_file})",
        )
    filename = data["filename"]
    return Response(
        content=data["csv"],
        media_type="text/csv; charset=utf-8",
        headers={"Content-Disposition": f'attachment; filename="{filename}"'},
    )


@app.get("/sensors")
async def get_sensor_data():
    if disable_arduino:
        raise HTTPException(
            status_code=503,
            detail="Módulo de sensores Arduino desactivado (--no-arduino)",
        )
    """
    Endpoint para obtener datos de un sensor específico.
    
    Args:
        sensor_type (str): Tipo de sensor ('tds', 'turbidez', 'todos')
        
    Returns:
        dict: Valores del sensor
  
    valid_types = ['tds', 'turbidez', 'todos']
    if sensor_type.lower() not in valid_types:
        raise HTTPException(status_code=400, detail=f"Tipo de sensor no válido. Opciones: {', '.join(valid_types)}")
    """

    try:
        print("hola")
        data = arduino.get_sensor_data('todos')
        print(data)
        if data:
            class SensorData:
                def __init__(self, **kwargs):
                    for key, value in kwargs.items():
                        setattr(self, key, value)
                        
            sensor_data = SensorData(**data)
            print("sensor_data =>", sensor_data)
            return {
                "status": "success",
                "data": {
                    "turbidez": sensor_data.turbidez,
                    "tds": sensor_data.tds,
                    "ph": sensor_data.ph,
                    "temperaturaMuestra": sensor_data.temp1,
                    "temperaturaSumergido": sensor_data.temp2,
                    "rayosUV": sensor_data.uv,
                    "latitud": random.uniform(-90, 90),
                    "longitud": random.uniform(-180, 180),
                }
            }
        else:
            raise HTTPException(status_code=500, detail="No se pudieron obtener los datos del sensor")
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.put("/change-water-bomb-mode")
async def change_water_bomb_mode(mode: WaterBombMode):
    global bomb_mode  # Acceder a la variable global bomb_mode
    try:
        if mode.mode not in ["none", "empty", "fill"]:
            return {
                "status": "error",
                "message": "Modo de bomba no válido. Opciones: none, empty, fill"
            }
        # Cambiar el modo de las bombas
        if mode.mode == "none":
            bomb_mode_none()
        elif mode.mode == "empty":
            bomb_mode_empty()
        elif mode.mode == "fill":
            bomb_mode_fill()
        # Actualizar el estado de las bombas
        bomb_mode = mode.mode
        return {
            "status": "success",
            "mode": bomb_mode,
            "current_status": get_current_status()
        }
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))