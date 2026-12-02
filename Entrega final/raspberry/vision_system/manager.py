"""Coordinador no bloqueante de AJUSTAR, CAPTURAR y CANCELAR.

- No toca cámara fija, chasis ni GPIO directamente.
- Servos solo a través de RoverController de Robo-Avanzada.
- Ajuste usa EXCLUSIVAMENTE centroide/imagen (no IMU ni ultrasónicos).
- Sensores se consultan solamente para el CSV, al capturar.
"""
from __future__ import annotations
import threading
import time
from datetime import datetime
from .config import load_config
from .camera_mobile import CamaraMovil
from .classifier import ShapeClassifier
from .capture import save_capture
from .features import draw_overlay
from .hardware_adapter import HardwareAdapter
from .segmentation import orange_mask,marker_contours
from .servo_adjust import calculate_servo_target
from .states import VisionState
from .tracking import TargetTracker

class _SharedCameraView:
    """Adaptador context manager para leer frames crudos desde un hub compartido sin reabrir la cámara."""

    def __init__(self, provider, timeout: float = 2.0):
        self._provider = provider
        self._timeout = timeout
        self._last_ts = 0.0

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return None

    def leer(self):
        result = self._provider(after_ts=self._last_ts, timeout=self._timeout)
        if result is None:
            raise RuntimeError('No se recibió un fotograma reciente de la cámara móvil compartida.')
        frame, ts = result
        self._last_ts = ts
        return frame


class VisionManager:
    COMMANDS=frozenset({'AJUSTAR','CAPTURAR','CANCELAR','VISION_ESTADO'})

    def __init__(self,controller,notify=None,frame_provider=None,camera_override=None):
        self.hw=HardwareAdapter(controller)
        self.notify=notify if notify is not None else (lambda msg,addr: print(msg))
        self._frame_provider=frame_provider
        self._camera_override=camera_override
        self._guard=threading.RLock()
        self._cancel=threading.Event()
        self._thread=None
        self.state=VisionState.IDLE
        self.last_label=''
        self.ready_at=None
        self.last_error=''
        self.last_capture=''

    def set_notify(self,notify):
        with self._guard:
            self.notify=notify if notify is not None else (lambda msg,addr: print(msg))

    def set_frame_provider(self,frame_provider,camera_override=None):
        with self._guard:
            self._frame_provider=frame_provider
            if camera_override is not None or frame_provider is None:
                self._camera_override=camera_override

    def get_overlay_status(self)->dict:
        with self._guard:
            return {
                'state': self.state.value,
                'last_label': self.last_label,
                'last_error': self.last_error,
                'last_capture': self.last_capture,
            }

    def _load_cfg(self):
        return load_config(camera_override=self._camera_override)

    def _open_camera(self,cfg):
        if self._frame_provider is not None:
            return _SharedCameraView(self._frame_provider)
        return CamaraMovil(usb=cfg.usb,csi=cfg.csi,ancho=cfg.width,alto=cfg.height)

    @classmethod
    def accepts_command(cls,cmd:str)->bool:
        return cmd.strip().upper() in cls.COMMANDS

    def _publish(self,message:str,address):
        try:
            self.notify(message,address)
        except Exception as exc:
            print(f'[VISION] No se pudo enviar aviso: {exc}')

    def handle_command(self,cmd:str,address)->str:
        op=cmd.strip().upper()
        if op=='AJUSTAR':
            return self.start_adjust(address)
        if op=='CAPTURAR':
            return self.start_capture(address)
        if op=='CANCELAR':
            self.cancel('Usuario')
            # Congelar movimiento pendiente del brazo mediante ALTO del firmware actual.
            # También detiene tracción: comportamiento conservador para cancelación manual.
            self.hw.stop_arm_via_alto()
            return '[VISION] CANCELADO; paro ALTO solicitado al ESP32'
        if op=='VISION_ESTADO':
            with self._guard:
                return f'[VISION] {self.state.value}; figura={self.last_label or "-"}; {self.last_error}'
        return '[VISION][ERROR] Comando no reconocido'

    def _start(self,target,address):
        self._cancel.clear()
        self.hw.allow()
        self._thread=threading.Thread(target=target,args=(address,),name='VisionWorker',daemon=True)
        self._thread.start()

    def start_adjust(self,address)->str:
        with self._guard:
            if self.state in (VisionState.ADJUSTING,VisionState.CAPTURING) or (self._thread and self._thread.is_alive()):
                return '[VISION][ERROR] Espera a que finalice el trabajo anterior'
            try:
                cfg=self._load_cfg()
            except Exception as exc:
                return f'[VISION][ERROR] Configuración de cámara: {exc}'
            if cfg.adjust_enabled:
                # Valida Jacobiano antes de que un comando pueda mover el brazo.
                if cfg.jacobian is None:
                    return '[VISION][ERROR] Jacobiano no calibrado'
            self.state=VisionState.ADJUSTING
            self.ready_at=None
            self.last_error=''
            self.last_label=''
            self._start(self._run_adjust,address)
            return '[VISION] AJUSTANDO; el resultado llegará a la terminal de monitoreo'

    def start_capture(self,address)->str:
        with self._guard:
            if self.state!=VisionState.READY:
                return '[VISION][ERROR] Ejecuta AJUSTAR y espera LISTO antes de CAPTURAR'
            if self._thread and self._thread.is_alive():
                return '[VISION][ERROR] El trabajo AJUSTAR todavía está cerrando; reintenta CAPTURAR'
            self.state=VisionState.CAPTURING
            self._start(self._run_capture,address)
            return '[VISION] CAPTURANDO; el resultado llegará a la terminal de monitoreo'

    def cancel(self,reason='Cancelado'):
        with self._guard:
            self._cancel.set()
            self.hw.cancel()
            if self.state in (VisionState.ADJUSTING,VisionState.READY,VisionState.CAPTURING):
                self.state=VisionState.CANCELLED
                self.ready_at=None
                self.last_error=reason

    def shutdown(self):
        self.cancel('Apagando')
        thr=self._thread
        if thr and thr.is_alive():
            thr.join(timeout=2.0)

    def _analyze(self,frame,cfg,tracker):
        mask=orange_mask(frame,cfg.hsv_min,cfg.hsv_max)
        contours=marker_contours(mask,cfg.min_area,cfg.max_area_ratio)
        return tracker.select(contours)

    @staticmethod
    def _within(center,shape,cfg):
        h,w=shape[:2]
        return abs(center.cx-w/2)<=cfg.tolerance_x and abs(center.cy-h/2)<=cfg.tolerance_y

    def _run_adjust(self,address):
        success=False
        try:
            cfg=self._load_cfg()
            classifier=ShapeClassifier()
            tracker=TargetTracker(cfg.max_target_jump_px)
            n_stable=0
            last_label=''
            deadline=time.monotonic()+cfg.max_adjust_seconds
            with self._open_camera(cfg) as camera:
                while not self._cancel.is_set() and time.monotonic()<deadline:
                    frame=camera.leer()
                    feat=self._analyze(frame,cfg,tracker)
                    if feat is None:
                        n_stable=0
                        continue
                    classification=classifier.predict(feat)
                    label=classification.label
                    if self._within(feat,frame.shape,cfg):
                        n_stable=n_stable+1 if label==last_label else 1
                        last_label=label
                        if n_stable>=cfg.stable_frames:
                            success=True
                            break
                        continue
                    n_stable=0
                    last_label=label
                    if not cfg.adjust_enabled:
                        raise RuntimeError('Marcador fuera de centro; actuadores DESHABILITADOS hasta calibrar el Jacobiano visual')
                    # El STATUS se usa para leer solo los ángulos actuales, NO el IMU ni los ultrasonidos.
                    status=self.hw.read_status(require_sensors=False)
                    next_angles=calculate_servo_target(
                        (feat.cx,feat.cy),frame.shape,(status.base_deg,status.elbow_deg),
                        cfg.jacobian,cfg.servo_limits,cfg.servo_step_max,cfg.servo_gain)
                    if self._cancel.is_set():
                        break
                    self.hw.set_arm(*next_angles)
                    self._cancel.wait(cfg.servo_settle_s)
            with self._guard:
                if self._cancel.is_set():
                    self.state=VisionState.CANCELLED
                    return
                if not success:
                    self.state=VisionState.ERROR
                    self.last_error='Tiempo máximo o marcador perdido sin alcanzar tolerancia'
                else:
                    self.state=VisionState.READY
                    self.ready_at=time.monotonic()
                    self.last_label=last_label
            if success:
                self._publish(f'[VISION] LISTO | figura={last_label} | marcador centrado y estable',address)
            else:
                self._publish(f'[VISION][ERROR] {self.last_error}',address)
        except Exception as exc:
            self._failed(exc,address)

    def _run_capture(self,address):
        try:
            cfg=self._load_cfg()
            if self._cancel.is_set():
                return
            classifier=ShapeClassifier()
            if cfg.require_model_for_capture and not classifier.trained:
                raise RuntimeError('Falta entrenar el perceptrón: models/perceptron.joblib')
            tracker=TargetTracker(cfg.max_target_jump_px)
            with self._open_camera(cfg) as camera:
                # Desechar algunos fotogramas y leer telemetría ANTES de la captura.
                camera.leer(); camera.leer()
                telemetry=self.hw.read_status(require_sensors=True)
                if telemetry.left_pct != 0 or telemetry.right_pct != 0:
                    raise RuntimeError('Las ruedas deben estar detenidas para CAPTURAR')
                t_status=time.monotonic()
                frame=camera.leer()
                acquired_at=datetime.now().astimezone()
                if time.monotonic()-t_status>cfg.max_frame_age_seconds:
                    raise RuntimeError('Telemetría demasiado antigua respecto a la foto; intenta CAPTURAR de nuevo')
            if self._cancel.is_set():
                return
            feat=self._analyze(frame,cfg,tracker)
            if feat is None or not self._within(feat,frame.shape,cfg):
                raise RuntimeError('Marcador ausente o descentrado; vuelve a ejecutar AJUSTAR')
            classification=classifier.predict(feat)
            if self.last_label not in ('','SIN_MODELO') and classification.label!=self.last_label:
                raise RuntimeError('La figura cambió después del ajuste; repite AJUSTAR')
            if self._cancel.is_set():
                return
            path,row=save_capture(frame,acquired_at,feat,classification,telemetry,jpeg_quality=cfg.jpeg_quality)
            with self._guard:
                if self._cancel.is_set():
                    self.state=VisionState.CANCELLED
                    return
                self.state=VisionState.CAPTURED
                self.ready_at=None
                self.last_capture=path.name
            self._publish(f'[VISION] CAPTURA_GUARDADA | {path.name} | CSV actualizado',address)
        except Exception as exc:
            self._failed(exc,address)

    def _failed(self,exc,address):
        with self._guard:
            if self._cancel.is_set():
                self.state=VisionState.CANCELLED
                return
            self.state=VisionState.ERROR
            self.last_error=str(exc)
            self.ready_at=None
        self._publish(f'[VISION][ERROR] {exc}',address)
