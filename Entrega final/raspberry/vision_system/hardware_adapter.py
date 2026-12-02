"""Usa la instancia UART de Robo-Avanzada, nunca abre un segundo puerto.

AVISO: accede al atributo interno _arduino de RoverController únicamente para
obtener [STATUS] estructurado. No se altera control.py y se comparte el mismo
lock/transporte serial existente. Se niega a actuar en modo simulación.
"""
from dataclasses import dataclass
import re
import threading

@dataclass(frozen=True)
class RoverTelemetry:
    left_pct: int
    right_pct: int
    base_deg: int
    elbow_deg: int
    yaw_deg: float
    imu_ok: bool
    us1_cm: float
    us2_cm: float
    mode: int
    # El firmware final solo publica STATUS de 9 campos. No inventar sensores.
    temperature_c: float | None = None
    ldr_pct: float | None = None

class HardwareAdapter:
    def __init__(self, controller):
        self._controller=controller
        self._command_lock=threading.RLock()
        self._cancelled=threading.Event()

    def cancel(self):
        # No detiene automáticamente motores: ALTO existente mantiene esa responsabilidad.
        self._cancelled.set()

    def allow(self):
        self._cancelled.clear()

    def _interface(self):
        obj=getattr(self._controller,'_arduino',None)
        if obj is None or not bool(getattr(obj,'is_connected',False)):
            raise RuntimeError('ESP32 no conectado físicamente. Modo simulación NO permitido para capturas/ajuste')
        return obj

    def read_status(self, require_sensors:bool=False)->RoverTelemetry:
        with self._command_lock:
            reply=self._interface().send_opcode('?')
        if not reply.startswith('[STATUS]'):
            raise RuntimeError(f'Lectura de sensores inválida: {reply}')
        vals=reply[len('[STATUS]'):].strip().split(',')
        if len(vals)!=9:
            raise RuntimeError('STATUS con número de campos incorrecto')
        try:
            left,right,base,elbow,yaw,imu_ok,us1,us2,mode=map(int,vals)
        except ValueError as e:
            raise RuntimeError('Campos STATUS no numéricos') from e
        if require_sensors and (not imu_ok or not (10 < us1 <= 4000 and 10 < us2 <= 4000)):
            raise RuntimeError('IMU o ultrasónicos inválidos; captura rechazada')
        return RoverTelemetry(left,right,base,elbow,yaw/10.0,bool(imu_ok),us1/10.0,us2/10.0,mode)

    def set_arm(self,base:int,elbow:int)->None:
        with self._command_lock:
            if self._cancelled.is_set():
                raise RuntimeError('Ajuste cancelado')
            self._interface()
            reply=self._controller.execute_command(f'BRAZO {base} {elbow}')
            if not reply.startswith('Moví el brazo') and not reply.startswith('Movi el brazo'):
                # Errores de comunicación jamás se interpretan como movimiento confirmado.
                raise RuntimeError(f'BRAZO no confirmado: {reply}')

    def stop_arm_via_alto(self):
        with self._command_lock:
            if not self._cancelled.is_set():
                self._cancelled.set()
            try:
                self._interface()
                self._controller.execute_command('ALTO')
            except Exception:
                pass
