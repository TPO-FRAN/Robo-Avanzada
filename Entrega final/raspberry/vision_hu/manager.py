"""Coordinador no bloqueante de AJUSTAR, CAPTURAR (independiente), PLANTILLA y CANCELAR."""
from __future__ import annotations

from datetime import datetime
from enum import Enum
import math
from pathlib import Path
import threading
import time

import numpy as np

from .camera import CameraDevice
from .capture import BASE as DEFAULT_BASE, save_capture
from .detector import HuShapeDetector, TemporalTracker


class VisionState(str, Enum):
    IDLE = "INACTIVO"
    ADJUSTING = "AJUSTANDO"
    READY = "LISTO"
    CAPTURING = "CAPTURANDO"
    CAPTURED = "CAPTURA_GUARDADA"
    CANCELLED = "CANCELADO"
    ERROR = "ERROR"


def calculate_servo_target(
    center_xy: tuple[float, float],
    image_shape: tuple[int, ...],
    current_angles: tuple[int, int],
    jacobian,
    limits=((0, 180), (0, 180)),
    max_step: float = 2.0,
    gain: float = 0.45,
    tolerance: tuple[int, int] = (0, 0),
) -> tuple[int, int]:
    if jacobian is None:
        raise RuntimeError("Falta calibración del Jacobiano px/grado: no se moverán servos")
    J = np.asarray(jacobian, dtype=np.float64)
    if J.shape != (2, 2) or not np.isfinite(J).all() or np.linalg.cond(J) > 100:
        raise RuntimeError("Jacobiano visual singular o mal condicionado; calibrar antes de AJUSTAR")
    h, w = image_shape[:2]
    tol_x, tol_y = tolerance
    dx = center_xy[0] - w / 2.0
    dy = center_xy[1] - h / 2.0
    if abs(dx) <= tol_x:
        dx = 0.0
    if abs(dy) <= tol_y:
        dy = 0.0
    error = np.array([dx, dy], dtype=np.float64)
    correction = -gain * np.linalg.solve(J, error)
    correction = np.clip(correction, -abs(max_step), abs(max_step))
    angles = []
    for idx, (current, delta, limit) in enumerate(zip(current_angles, correction, limits)):
        step = float(delta)
        if abs(step) > 1e-6 and abs(step) < 1.0:
            step = math.copysign(1.0, step)
        requested = int(round(current + step))
        bounded = max(int(limit[0]), min(int(limit[1]), requested))
        angles.append(bounded)
    return tuple(angles)


class _SharedCameraView:
    """Adaptador context manager para leer frames crudos desde ArmVisionCameraHub sin reabrir hardware."""

    def __init__(self, provider, timeout: float = 2.0):
        self._provider = provider
        self._timeout = timeout
        self._last_ts = 0.0

    def discard_until_now(self) -> None:
        self._last_ts = time.monotonic()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return None

    def leer(self) -> np.ndarray:
        result = self._provider(after_ts=self._last_ts, timeout=self._timeout)
        if result is None:
            raise RuntimeError("No se recibió un fotograma reciente de la cámara móvil compartida.")
        frame, ts = result
        self._last_ts = ts
        return frame


class HuVisionManager:
    COMMANDS = frozenset({
        "AJUSTAR",
        "CAPTURAR",
        "CANCELAR",
        "VISION_ESTADO",
        "PLANTILLA",
        "RECARGAR_PLANTILLAS",
    })

    def __init__(
        self,
        controller,
        notify=None,
        frame_provider=None,
        snapshot_provider=None,
        detector: HuShapeDetector | None = None,
        camera_source: tuple[str, int | str] | None = None,
        capturas_dir: Path | None = None,
        csv_path: Path | None = None,
    ):
        self.controller = controller
        self.notify = notify if notify is not None else (lambda msg, addr: print(msg))
        self._frame_provider = frame_provider
        self._snapshot_provider = snapshot_provider
        self.detector = detector if detector is not None else HuShapeDetector()
        self._camera_source = camera_source
        self.capturas_dir = Path(capturas_dir) if capturas_dir is not None else (DEFAULT_BASE / "capturas")
        self.csv_path = Path(csv_path) if csv_path is not None else (DEFAULT_BASE / "resultados.csv")

        self._guard = threading.RLock()
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self.state = VisionState.IDLE
        self.last_label = ""
        self.last_error = ""
        self.last_capture = ""
        self.last_capture_id = ""
        self._captures: list[dict] = []

    @classmethod
    def accepts_command(cls, cmd: str) -> bool:
        tokens = cmd.strip().split()
        return bool(tokens) and tokens[0].upper() in cls.COMMANDS

    def set_notify(self, notify) -> None:
        with self._guard:
            self.notify = notify if notify is not None else (lambda msg, addr: print(msg))

    def set_providers(
        self,
        frame_provider=None,
        snapshot_provider=None,
        camera_source: tuple[str, int | str] | None = None,
    ) -> None:
        with self._guard:
            self._frame_provider = frame_provider
            self._snapshot_provider = snapshot_provider
            if camera_source is not None or frame_provider is None:
                self._camera_source = camera_source

    def get_overlay_status(self) -> dict:
        with self._guard:
            return {
                "state": self.state.value,
                "last_label": self.last_label,
                "last_error": self.last_error,
                "last_capture": self.last_capture,
                "last_capture_id": self.last_capture_id,
                "captures_count": len(self._captures),
            }

    def list_captures(self) -> list[dict]:
        from urllib.parse import quote

        with self._guard:
            return [
                {
                    "capture_id": item["capture_id"],
                    "filename": item["filename"],
                    "image_url": f"/capturas/{quote(item['filename'])}",
                    "row": dict(item["row"]),
                }
                for item in self._captures
            ]

    def get_capture_image_bytes(self, filename: str) -> bytes | None:
        raw_name = str(filename or "").strip()
        if not raw_name or Path(raw_name).name != raw_name or "/" in raw_name or "\\" in raw_name:
            return None
        if not raw_name.lower().endswith(".jpg"):
            return None
        root = self.capturas_dir.resolve()
        candidate = (root / raw_name).resolve()
        if candidate.parent != root or not candidate.is_file():
            return None
        try:
            return candidate.read_bytes()
        except OSError:
            return None

    def get_live_detection_summary(self) -> str:
        """Resume la figura actualmente visible por la cámara móvil para el comando ESTADO."""
        snap = None
        if self._snapshot_provider is not None:
            try:
                snap = self._snapshot_provider(max_age_s=2.0)
            except Exception:
                snap = None
        if snap is None:
            return "Cámara móvil=Sin señal"
        frame, analysis, _ = snap
        if analysis is None and frame is not None:
            try:
                analysis = self.detector.analyze(frame, update_tracker=False)
            except Exception:
                return "Cámara móvil=Sin señal"
        primary = analysis.primary if analysis is not None else None
        if primary is None:
            return "Cámara móvil=Sin figura en vista"
        pos_txt = "centrada" if primary.centered else "sin centrar"
        if primary.confirmed:
            return f"Cámara móvil={primary.label} ({pos_txt}, score={primary.score:.2f})"
        pos_obj = "centrado" if primary.centered else "sin centrar"
        return f"Cámara móvil=Objeto naranja sin identificar ({pos_obj})"

    def _publish(self, message: str, address) -> None:
        try:
            self.notify(message, address)
        except Exception as exc:
            print(f"[VISION] No se pudo enviar aviso: {exc}")

    def _open_camera(self):
        if self._frame_provider is not None:
            return _SharedCameraView(self._frame_provider)
        if self._camera_source is None:
            raise RuntimeError("No hay cámara móvil configurada ni hub activo.")
        src_type, dev = self._camera_source
        if str(src_type).lower() == "usb":
            return CameraDevice(usb=dev)
        if str(src_type).lower() == "csi":
            return CameraDevice(csi=int(dev))
        raise RuntimeError(f"Tipo de cámara móvil inválido: {src_type!r}")

    def handle_command(self, cmd: str, address) -> str:
        tokens = cmd.strip().split()
        if not tokens:
            return "[VISION][ERROR] Comando vacío"
        op = tokens[0].upper()
        args = tokens[1:]

        if op == "AJUSTAR":
            return self.start_adjust(address)
        if op == "CAPTURAR":
            return self.start_capture(address)
        if op == "CANCELAR":
            self.cancel("Usuario")
            try:
                self.controller.execute_command("ALTO")
            except Exception:
                pass
            return "[VISION] CANCELADO; paro ALTO solicitado al ESP32"
        if op == "VISION_ESTADO":
            with self._guard:
                tpl_total = self.detector.total_templates()
                adj = "AUTO" if self.detector.cfg.adjust_enabled else "MANUAL"
                return (
                    f"[VISION] {self.state.value}; figura={self.last_label or '-'}; "
                    f"plantillas={tpl_total}; ajuste={adj}; "
                    f"ultima={self.last_capture or '-'}; {self.last_error}"
                )
        if op == "PLANTILLA":
            if len(args) != 1:
                return "[VISION][ERROR] Sintaxis: PLANTILLA <1-4|square|triangle|irregular_1|irregular_2>"
            return self._save_template_command(args[0])
        if op == "RECARGAR_PLANTILLAS":
            counts = self.detector.reload_templates()
            summary = ", ".join(f"{k}={v}" for k, v in counts.items())
            return f"[VISION] PLANTILLAS_RECARGADAS | {summary}"
        return "[VISION][ERROR] Comando no reconocido"

    def _save_template_command(self, selector: str) -> str:
        with self._guard:
            if self._thread and self._thread.is_alive():
                return "[VISION][ERROR] Espera a que termine AJUSTAR/CAPTURAR antes de guardar plantilla"
        try:
            frame = None
            if self._snapshot_provider is not None:
                snap = self._snapshot_provider(max_age_s=2.0)
                if snap is not None:
                    frame = snap[0]
            if frame is None:
                with self._open_camera() as cam:
                    frame = cam.leer()
            path, human_label = self.detector.save_template_from_frame(frame, selector)
            return f"[VISION] PLANTILLA_GUARDADA | clase={human_label} | archivo={path.name}"
        except Exception as exc:
            return f"[VISION][ERROR] {exc}"

    def _start_worker(self, target, *args) -> None:
        self._cancel.clear()
        self._thread = threading.Thread(target=target, args=args, name="VisionHuWorker", daemon=True)
        self._thread.start()

    def _await_finished_worker(self) -> None:
        with self._guard:
            if self.state in (VisionState.ADJUSTING, VisionState.CAPTURING):
                return
            thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.3)

    def start_adjust(self, address) -> str:
        self._await_finished_worker()
        with self._guard:
            if self.state in (VisionState.ADJUSTING, VisionState.CAPTURING) or (
                self._thread and self._thread.is_alive()
            ):
                return "[VISION][ERROR] Espera a que finalice el trabajo anterior"
            if self.detector.total_templates() == 0:
                return "[VISION][ERROR] No hay plantillas en shape_templates"
            self.state = VisionState.ADJUSTING
            self.last_error = ""
            self.last_label = ""
            self._start_worker(self._run_adjust, address)
            return "[VISION] AJUSTANDO; el resultado llegará a la terminal"

    def start_capture(self, address) -> str:
        self._await_finished_worker()
        with self._guard:
            if self.state in (VisionState.ADJUSTING, VisionState.CAPTURING) or (
                self._thread and self._thread.is_alive()
            ):
                return "[VISION][ERROR] Espera a que finalice el trabajo anterior"
            estado_ajuste = "AJUSTADO" if self.state == VisionState.READY else "DIRECTO"
            self.state = VisionState.CAPTURING
            self.last_error = ""
            self._start_worker(self._run_capture, address, estado_ajuste)
            return f"[VISION] CAPTURANDO ({estado_ajuste}); el resultado llegará a la terminal"

    def cancel(self, reason: str = "Cancelado") -> None:
        with self._guard:
            self._cancel.set()
            if self.state in (VisionState.ADJUSTING, VisionState.READY, VisionState.CAPTURING):
                self.state = VisionState.CANCELLED
                self.last_error = reason

    def shutdown(self) -> None:
        self.cancel("Apagando")
        thr = self._thread
        if thr and thr.is_alive():
            thr.join(timeout=2.0)

    def _run_adjust(self, address) -> None:
        success = False
        last_label = ""
        last_dx = 0.0
        last_dy = 0.0
        ever_detected = False
        last_angles: tuple[int, int] | None = None
        try:
            cfg = self.detector.cfg
            n_stable = 0
            deadline = time.monotonic() + cfg.timeout_s
            local_tracker = TemporalTracker(cfg.history, cfg.min_votes, cfg.max_missing)
            active_J = (
                np.array(cfg.jacobian, dtype=np.float64)
                if cfg.jacobian is not None
                else None
            )
            flipped = [False, False]
            last_cmd: tuple[float, float, int, int] | None = None

            with self._open_camera() as camera:
                while not self._cancel.is_set() and time.monotonic() < deadline:
                    frame = camera.leer()
                    analysis = self.detector.analyze(
                        frame, update_tracker=True, tracker=local_tracker
                    )
                    target = analysis.primary
                    if target is None:
                        n_stable = 0
                        last_cmd = None
                        continue
                    ever_detected = True
                    h, w = frame.shape[:2]
                    last_dx = target.cx - w / 2.0
                    last_dy = target.cy - h / 2.0
                    label = target.label
                    if target.centered:
                        n_stable = n_stable + 1 if label == last_label else 1
                        last_label = label
                        last_cmd = None
                        if n_stable >= cfg.stable_frames:
                            success = True
                            break
                        continue
                    n_stable = 0
                    last_label = label
                    if cfg.adjust_enabled and active_J is not None:
                        if (
                            last_cmd is not None
                            and active_J[0, 1] == 0.0
                            and active_J[1, 0] == 0.0
                        ):
                            prev_dx, prev_dy, delta_b, delta_e = last_cmd
                            if (
                                abs(delta_b) >= 1
                                and not flipped[0]
                                and abs(last_dx) > abs(prev_dx) + 8.0
                            ):
                                active_J[0, 0] = -active_J[0, 0]
                                flipped[0] = True
                            if (
                                abs(delta_e) >= 1
                                and not flipped[1]
                                and abs(last_dy) > abs(prev_dy) + 8.0
                            ):
                                active_J[1, 1] = -active_J[1, 1]
                                flipped[1] = True

                        telemetry = self.controller.read_telemetry()
                        if telemetry is None:
                            raise RuntimeError("No se pudo leer ángulos actuales del brazo desde ESP32")
                        cur_angles = (telemetry.arm_base_deg, telemetry.arm_elbow_deg)
                        next_angles = calculate_servo_target(
                            (target.cx, target.cy),
                            frame.shape,
                            cur_angles,
                            active_J,
                            cfg.servo_limits,
                            cfg.max_servo_step_deg,
                            cfg.gain,
                            tolerance=(cfg.tolerance_x, cfg.tolerance_y),
                        )
                        if next_angles == cur_angles:
                            raise RuntimeError(
                                f"Límite del brazo alcanzado sin centrar "
                                f"(base={next_angles[0]}°, codo={next_angles[1]}°, "
                                f"dx={last_dx:+.0f}, dy={last_dy:+.0f} px)"
                            )
                        if self._cancel.is_set():
                            break
                        reply = self.controller.execute_command(
                            f"BRAZO {next_angles[0]} {next_angles[1]}"
                        )
                        if reply.startswith("[ERROR]"):
                            raise RuntimeError(reply)
                        last_cmd = (
                            last_dx,
                            last_dy,
                            next_angles[0] - cur_angles[0],
                            next_angles[1] - cur_angles[1],
                        )
                        last_angles = next_angles
                        self._cancel.wait(cfg.settle_s)
                        if hasattr(camera, "discard_until_now"):
                            camera.discard_until_now()
                    else:
                        self._cancel.wait(0.08)

            with self._guard:
                if self._cancel.is_set():
                    self.state = VisionState.CANCELLED
                    return
                if success:
                    self.state = VisionState.READY
                    self.last_label = last_label
                    self.last_error = ""
                else:
                    self.state = VisionState.ERROR
                    if not ever_detected:
                        self.last_error = (
                            "No se detectó marcador naranja en la cámara móvil dentro del tiempo máximo"
                        )
                    elif not cfg.adjust_enabled:
                        self.last_error = (
                            f"Marcador sin centrar (dx={last_dx:+.0f}, dy={last_dy:+.0f} px; "
                            "ajuste auto deshabilitado; puedes usar CAPTURAR directo)"
                        )
                    else:
                        self.last_error = (
                            f"Tiempo máximo sin centrar (dx={last_dx:+.0f}, dy={last_dy:+.0f} px)"
                        )

            if success:
                arm_txt = (
                    f" | brazo=(base={last_angles[0]}°, codo={last_angles[1]}°)"
                    if last_angles is not None
                    else ""
                )
                self._publish(
                    f"[VISION] LISTO | figura={last_label}{arm_txt} | marcador centrado y estable",
                    address,
                )
            else:
                self._publish(f"[VISION][ERROR] {self.last_error}", address)
        except Exception as exc:
            self._failed(exc, address)

    def _run_capture(self, address, estado_ajuste: str) -> None:
        try:
            if self._cancel.is_set():
                return

            frame = None
            analysis = None
            if self._snapshot_provider is not None:
                snap = self._snapshot_provider(max_age_s=2.0)
                if snap is not None:
                    frame, analysis, _ = snap

            if frame is None:
                with self._open_camera() as camera:
                    frame = camera.leer()
                analysis = self.detector.analyze(frame, update_tracker=True)
            elif analysis is None:
                analysis = self.detector.analyze(frame, update_tracker=True)

            if self._cancel.is_set():
                return

            telemetry = self.controller.read_telemetry()
            acquired_at = datetime.now().astimezone()
            target = analysis.primary if analysis is not None else None
            path, row = save_capture(
                frame,
                acquired_at,
                target,
                telemetry,
                estado_ajuste=estado_ajuste,
                folder=self.capturas_dir,
                csv_path=self.csv_path,
                jpeg_quality=self.detector.cfg.jpeg_quality,
            )

            with self._guard:
                if self._cancel.is_set():
                    self.state = VisionState.CANCELLED
                    return
                self.state = VisionState.CAPTURED
                self.last_capture = path.name
                self.last_capture_id = str(row["capture_id"])
                self.last_label = row["figura"]
                self.last_error = ""
                self._captures.append(
                    {
                        "capture_id": str(row["capture_id"]),
                        "filename": path.name,
                        "row": dict(row),
                    }
                )
                if len(self._captures) > 500:
                    self._captures = self._captures[-500:]

            temp_str = f"{row['temperatura_c']}°C" if row["temperatura_c"] != "" else "N/D"
            ldr_str = f"{row['ldr_pct']}%" if row["ldr_pct"] != "" else "N/D"
            self._publish(
                f"[VISION] CAPTURA_GUARDADA | {path.name} | figura={row['figura']} | "
                f"Temp={temp_str} | LDR={ldr_str} | modo={estado_ajuste} | CSV actualizado",
                address,
            )
        except Exception as exc:
            self._failed(exc, address)

    def _failed(self, exc: Exception, address) -> None:
        with self._guard:
            if self._cancel.is_set():
                self.state = VisionState.CANCELLED
                return
            self.state = VisionState.ERROR
            self.last_error = str(exc)
        self._publish(f"[VISION][ERROR] {exc}", address)
