import sys
import threading
from constants import disable_waterbomb, is_simulation_mode

# Configuración de los pines GPIO donde se conectarán las bombas (lógica activa en LOW)
ESC_PIN1 = 23  # Bomba de llenado
ESC_PIN2 = 24  # Bomba de vaciado


class _MockDigitalOutput:
    def __init__(self, pin, initial_value=True):
        self.pin = pin
        self.value = initial_value

    def on(self):
        self.value = True

    def off(self):
        self.value = False


if is_simulation_mode or disable_waterbomb:
    pump_fill = _MockDigitalOutput(ESC_PIN1, initial_value=True)
    pump_empty = _MockDigitalOutput(ESC_PIN2, initial_value=True)
    if disable_waterbomb:
        print("Módulo de bombas de agua desactivado (--no-waterbomb): bombas en modo mock.")
    else:
        print("Modo simulación activado: bombas de agua simuladas.")
else:
    from gpiozero import DigitalOutputDevice
    from gpiozero.pins.lgpio import LGPIOFactory

    factory = LGPIOFactory()
    # Inicializar en HIGH para mantener ambas bombas apagadas al arrancar
    pump_fill = DigitalOutputDevice(ESC_PIN1, initial_value=True, pin_factory=factory)
    pump_empty = DigitalOutputDevice(ESC_PIN2, initial_value=True, pin_factory=factory)

def bomb_mode_none():
    """
    Modo NONE: Apaga ambas bombas.
    """
    pump_fill.on()   # Set pin 23 HIGH
    pump_empty.on()  # Set pin 24 HIGH
    print("Bomb mode set to NONE: both pumps OFF")

def bomb_mode_empty():
    """
    Modo EMPTY: Activa la bomba de vaciado y apaga la de llenado.
    """
    pump_fill.on()   # Set pin 23 HIGH
    pump_empty.off()   # Set pin 24 LOW
    print("Bomb mode set to EMPTY: empty pump ON, fill pump OFF")

def bomb_mode_fill():
    """
    Modo FILL: Activa la bomba de llenado y apaga la de vaciado.
    """
    pump_fill.off()    # Set pin 23 LOW
    pump_empty.on()  # Set pin 24 HIGH
    print("Bomb mode set to FILL: fill pump ON, empty pump OFF")

def print_usage():
    print("Uso: python bomb_control_terminal.py [none|empty|fill]")
    print("  none  -> Apaga ambas bombas")
    print("  empty -> Enciende la bomba de vaciado")
    print("  fill  -> Enciende la bomba de llenado")

def command_listener():
    """
    Escucha los comandos del usuario en un hilo separado.
    """
    while True:
        command = input("Ingrese comando (none|empty|fill): ").lower()
        if command == "none":
            bomb_mode_none()
        elif command == "empty":
            bomb_mode_empty()
        elif command == "fill":
            bomb_mode_fill()
        else:
            print(f"Comando desconocido: {command}")
            print_usage()

if __name__ == "__main__":
     # Al iniciar, poner los pines en HIGH (bombas apagadas)
    bomb_mode_none()
    # Iniciar el hilo para escuchar comandos
    listener_thread = threading.Thread(target=command_listener)
    listener_thread.daemon = True  # Permitir que el hilo se cierre al finalizar el programa
    listener_thread.start()

    # Mantener el programa en ejecución
    try:
        while True:
            pass  # El programa principal puede hacer otras tareas aquí
    except KeyboardInterrupt:
        print("Programa terminado.")
        sys.exit(0)
