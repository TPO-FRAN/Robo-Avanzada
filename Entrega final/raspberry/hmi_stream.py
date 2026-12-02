#!/usr/bin/env python3
"""HTTP de solo lectura para la HMI.

/fija.jpg sirve la cámara USB inferior del rover, independiente de ArUco.
/movil.jpg (y /brazo.jpg) sirve la cámara móvil del brazo con
el pipeline de vision_system en vivo (HSV, contorno, Hu, Perceptrón y overlay)
siendo ArmVisionCameraHub el único propietario físico de dicha cámara.
"""
from __future__ import annotations

import os
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


class ArmVisionCameraHub:
    """Único propietario de la cámara móvil del brazo: sirve JPEG anotado y frames crudos."""

    def __init__(
        self,
        *,
        usb=None,
        csi=None,
        width=640,
        height=480,
        vision_enabled: bool = True,
        vision_manager=None,
        swap_rb: bool = False,
        config_path=None,
        label: str = "MÓVIL",
    ):
        self.usb, self.csi = usb, csi
        self.width, self.height = width, height
        self.vision_enabled = bool(vision_enabled)
        self.swap_rb = bool(swap_rb)
        self.config_path = Path(config_path) if config_path is not None else None
        self.label = str(label)
        self._vision_manager = vision_manager

        self._frame = None
        self._timestamp = 0.0
        self._raw_frame = None
        self._raw_ts = 0.0
        self._error = f"Cámara {self.label.lower()} todavía no iniciada"

        self._lock = threading.Lock()
        self._frame_cond = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._started = False
        thread_name = "HMIFixedCamera" if self.label.upper() == "FIJA" else "HMIArmVisionCamera"
        self._thread = threading.Thread(
            target=self._capture_loop, name=thread_name, daemon=True
        )
        self._vision_status = {
            "habilitada": self.vision_enabled,
            "modelo_cargado": False,
            "ajuste_habilitado": False,
            "detectado": False,
            "figura_actual": "",
            "area_px2": 0.0,
            "centroide": None,
            "centrado": False,
            "estado": "INACTIVO" if self.vision_enabled else "DESACTIVADA",
            "ultima_captura": "",
            "ultimo_error": "",
        }

    def set_vision_manager(self, vision_manager):
        with self._lock:
            self._vision_manager = vision_manager

    def start(self):
        with self._lock:
            if self._started:
                return
            self._started = True
        self._thread.start()

    def get_jpeg(self):
        with self._lock:
            if self._frame is None or time.monotonic() - self._timestamp > 2.0:
                return None
            return self._frame

    def get_error(self):
        with self._lock:
            return self._error

    def get_latest_raw_frame(self, max_age_s: float = 2.0):
        with self._lock:
            if self._raw_frame is None or time.monotonic() - self._raw_ts > max_age_s:
                return None
            return self._raw_frame.copy(), self._raw_ts

    def wait_next_raw_frame(self, after_ts: float = 0.0, timeout: float = 2.0):
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._frame_cond:
            while not self._stop.is_set():
                if (
                    self._raw_frame is not None
                    and self._raw_ts > after_ts
                    and (time.monotonic() - self._raw_ts) <= 2.0
                ):
                    return self._raw_frame.copy(), self._raw_ts
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._frame_cond.wait(timeout=min(remaining, 0.25))
        return None

    def get_vision_status(self) -> dict:
        with self._lock:
            status = dict(self._vision_status)
            vm = self._vision_manager
        if vm is not None:
            try:
                vm_status = vm.get_overlay_status()
                status["estado"] = vm_status.get("state", status["estado"])
                status["ultima_captura"] = vm_status.get("last_capture", "")
                if vm_status.get("last_error"):
                    status["ultimo_error"] = vm_status["last_error"]
            except Exception:
                pass
        return status

    def stop(self):
        self._stop.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        if self._thread.is_alive():
            self._thread.join(timeout=2)

    def _publish_raw_only(self, frame_bgr):
        now = time.monotonic()
        with self._frame_cond:
            self._raw_frame = frame_bgr.copy()
            self._raw_ts = now
            self._frame_cond.notify_all()
        return now

    def _publish_raw_frame(self, frame_bgr, jpeg_bytes: bytes, vision_info: dict | None = None):
        now = time.monotonic()
        with self._frame_cond:
            self._raw_frame = frame_bgr.copy()
            self._raw_ts = now
            self._frame = jpeg_bytes
            self._timestamp = now
            self._error = ""
            if vision_info is not None:
                self._vision_status.update(vision_info)
            self._frame_cond.notify_all()

    def process_frame(self, frame_bgr, cfg, tracker, classifier):
        from vision_system.features import draw_overlay
        from vision_system.segmentation import marker_contours, orange_mask

        mask = orange_mask(frame_bgr, cfg.hsv_min, cfg.hsv_max)
        contours = marker_contours(mask, cfg.min_area, cfg.max_area_ratio)
        feat = tracker.select(contours)
        h, w = frame_bgr.shape[:2]

        with self._lock:
            vm = self._vision_manager
        vm_state = "MONITOREO"
        if vm is not None:
            try:
                vm_state = vm.get_overlay_status().get("state", vm_state)
            except Exception:
                pass

        if feat is not None:
            pred = classifier.predict(feat)
            label = pred.label
            centered = (
                abs(feat.cx - w / 2) <= cfg.tolerance_x
                and abs(feat.cy - h / 2) <= cfg.tolerance_y
            )
            area_px2 = round(float(feat.area_px2), 1)
            centroide = [round(float(feat.cx), 1), round(float(feat.cy), 1)]
        else:
            label = "SIN MARCADOR"
            centered = False
            area_px2 = 0.0
            centroide = None

        model_tag = "Modelo OK" if classifier.trained else "SIN_MODELO"
        adj_tag = "Ajuste AUTO" if cfg.adjust_enabled else "Ajuste MANUAL"
        status_text = f"{vm_state} | {model_tag} | {adj_tag}"

        annotated = draw_overlay(
            frame_bgr,
            feat,
            label,
            tolerance_xy=(cfg.tolerance_x, cfg.tolerance_y),
            status_text=status_text,
            centered=centered,
        )
        info = {
            "habilitada": True,
            "modelo_cargado": bool(classifier.trained),
            "ajuste_habilitado": bool(cfg.adjust_enabled),
            "detectado": feat is not None,
            "figura_actual": label if feat is not None else "",
            "area_px2": area_px2,
            "centroide": centroide,
            "centrado": centered,
            "ultimo_error": "",
        }
        return annotated, info

    def _load_vision_runtime(self):
        from vision_system.classifier import ShapeClassifier
        from vision_system.config import CONFIG_PATH, load_config
        from vision_system.tracking import TargetTracker

        cfg_path = self.config_path or CONFIG_PATH
        source = ("usb", self.usb) if self.usb is not None else ("csi", self.csi)
        cfg = load_config(cfg_path, camera_override=source)
        classifier = ShapeClassifier()
        tracker = TargetTracker(cfg.max_target_jump_px)
        model_mtime = (
            classifier.model_path.stat().st_mtime
            if classifier.model_path.is_file()
            else None
        )
        return cfg, classifier, tracker, model_mtime

    def _capture_loop(self):
        # Importaciones tardías: las cámaras USB necesitan OpenCV.
        try:
            import cv2
            from vision_system.camera_mobile import CamaraMovil
        except Exception as exc:
            with self._lock:
                self._error = f"Faltan dependencias de la cámara móvil: {exc}"
            return

        cfg = None
        classifier = None
        tracker = None
        model_mtime = None
        last_model_check = 0.0

        if self.vision_enabled:
            try:
                cfg, classifier, tracker, model_mtime = self._load_vision_runtime()
                with self._lock:
                    self._vision_status["modelo_cargado"] = bool(classifier.trained)
                    self._vision_status["ajuste_habilitado"] = bool(cfg.adjust_enabled)
                    self._vision_status["ultimo_error"] = ""
            except Exception as exc:
                cfg = None
                with self._lock:
                    self._vision_status["ultimo_error"] = f"Visión en modo crudo: {exc}"

        last_logged_error = None
        was_connected = False
        while not self._stop.is_set():
            try:
                with CamaraMovil(
                    usb=self.usb,
                    csi=self.csi,
                    ancho=self.width,
                    alto=self.height,
                ) as camera:
                    with self._lock:
                        self._error = ""
                    if not was_connected or last_logged_error is not None:
                        print(f"[HMI {self.label}] Cámara conectada.")
                    was_connected = True
                    last_logged_error = None
                    while not self._stop.is_set():
                        frame = camera.leer()
                        if self.label.upper() == "FIJA":
                            frame = cv2.rotate(frame, cv2.ROTATE_180)
                        # Picamera2 en RGB888 ya entrega orden BGR para OpenCV;
                        # solo permutar canales si se solicitó explícitamente.
                        if self.swap_rb:
                            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

                        self._publish_raw_only(frame)

                        output_frame = frame
                        vision_info = None
                        if self.vision_enabled and cfg is not None:
                            now = time.monotonic()
                            if now - last_model_check >= 2.0:
                                last_model_check = now
                                try:
                                    cur_mtime = (
                                        classifier.model_path.stat().st_mtime
                                        if classifier.model_path.is_file()
                                        else None
                                    )
                                    if cur_mtime != model_mtime:
                                        from vision_system.classifier import ShapeClassifier

                                        classifier = ShapeClassifier()
                                        model_mtime = cur_mtime
                                except Exception:
                                    pass
                            try:
                                output_frame, vision_info = self.process_frame(
                                    frame, cfg, tracker, classifier
                                )
                            except Exception as exc:
                                output_frame = frame
                                vision_info = {"ultimo_error": f"Error overlay visión: {exc}"}

                        ok, encoded = cv2.imencode(
                            ".jpg", output_frame, [cv2.IMWRITE_JPEG_QUALITY, 75]
                        )
                        if not ok:
                            raise RuntimeError("No se pudo codificar fotograma JPEG")
                        with self._lock:
                            self._frame = encoded.tobytes()
                            self._timestamp = time.monotonic()
                            self._error = ""
                            if vision_info is not None:
                                self._vision_status.update(vision_info)
                        # Limita codificación para dejar CPU disponible al control A*.
                        self._stop.wait(0.08)
            except Exception as exc:
                err_msg = str(exc)
                with self._lock:
                    self._frame = None
                    self._raw_frame = None
                    self._error = err_msg
                with self._frame_cond:
                    self._frame_cond.notify_all()
                if err_msg != last_logged_error:
                    print(f"[HMI {self.label}] {err_msg}. Reintentando en segundo plano...")
                    last_logged_error = err_msg
                was_connected = False
                self._stop.wait(2.0)


# Alias retrocompatible si algún script externo importa el nombre anterior.
MobileCameraReader = ArmVisionCameraHub


class HMIImageServer:
    """Exporta snapshots HTTP (/fija.jpg, /movil.jpg, /estado) sin alterar el protocolo UDP/TCP."""

    def __init__(
        self,
        rover_udp_server=None,
        *,
        ip="0.0.0.0",
        port=8080,
        mobile_usb=None,
        mobile_csi=None,
        arm_hub: ArmVisionCameraHub | None = None,
        vision_enabled: bool = True,
        vision_manager=None,
        fixed_usb=None,
    ):
        self.rover = rover_udp_server
        self._vision_manager = vision_manager
        if arm_hub is not None:
            self.mobile = arm_hub
        elif mobile_usb is not None or mobile_csi is not None:
            self.mobile = ArmVisionCameraHub(
                usb=mobile_usb,
                csi=mobile_csi,
                vision_enabled=vision_enabled,
                vision_manager=vision_manager,
            )
        else:
            self.mobile = None

        # La cámara fija no participa en el reconocimiento del brazo.
        def usb_path(source):
            value = str(source)
            return os.path.realpath("/dev/video" + value if value.isdecimal() else value)

        mobile_source = self.mobile.usb if self.mobile is not None else None
        if fixed_usb is not None and mobile_source is not None:
            if usb_path(fixed_usb) == usb_path(mobile_source):
                raise ValueError("Las cámaras fija y móvil deben usar dispositivos USB distintos.")
        self.fixed = (
            ArmVisionCameraHub(usb=fixed_usb, vision_enabled=False, label="FIJA")
            if fixed_usb is not None else None
        )

        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                # Evita llenar la terminal con ~10 solicitudes por segundo.
                return

            def _send(self, code, payload: bytes, content_type: str):
                try:
                    self.send_response(code)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(payload)))
                    self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    self.wfile.write(payload)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/fija.jpg":
                    payload = owner._fixed_image()
                elif path in ("/movil.jpg", "/brazo.jpg"):
                    payload = owner.mobile.get_jpeg() if owner.mobile else None
                elif path in ("/", "/estado"):
                    pose = owner.rover.get_camera_pose() if owner.rover is not None else {}
                    if owner.mobile is not None:
                        vision_info = owner.mobile.get_vision_status()
                    elif owner._vision_manager is not None:
                        vm_st = owner._vision_manager.get_overlay_status()
                        vision_info = {
                            "habilitada": True,
                            "estado": vm_st.get("state", "INACTIVO"),
                            "ultima_captura": vm_st.get("last_capture", ""),
                            "ultimo_error": vm_st.get("last_error", ""),
                        }
                    else:
                        vision_info = {"habilitada": False, "estado": "NO_CONFIGURADA"}

                    fixed_ready = owner._fixed_image() is not None
                    mobile_ready = (owner.mobile.get_jpeg() is not None) if owner.mobile else False
                    result = {
                        "fija_configurada": owner.fixed is not None,
                        "fija_conectada": fixed_ready,
                        "fija_actualizada": fixed_ready,
                        "fija_error": owner.fixed.get_error() if owner.fixed else "Configura --fixed-usb",
                        "aruco_conectada": bool(pose.get("connected")),
                        "aruco_actualizada": pose.get("age_s", 999.0) < 2.0,
                        "movil_configurada": owner.mobile is not None,
                        "movil_conectada": mobile_ready,
                        "movil_actualizada": mobile_ready,
                        "movil_error": owner.mobile.get_error()
                        if owner.mobile
                        else "Configura --mobile-usb/--mobile-csi o vision_system/config.json",
                        "vision": vision_info,
                        "endpoints": ["/fija.jpg", "/movil.jpg", "/estado"],
                    }
                    self._send(
                        200,
                        json.dumps(result, ensure_ascii=False).encode("utf-8"),
                        "application/json; charset=utf-8",
                    )
                    return
                else:
                    self._send(404, b"No encontrado", "text/plain; charset=utf-8")
                    return

                if payload is None:
                    self._send(503, b"Camara sin fotograma reciente", "text/plain; charset=utf-8")
                else:
                    self._send(200, payload, "image/jpeg")

        self._http = ThreadingHTTPServer((ip, port), Handler)
        self._http.daemon_threads = True
        self._thread = threading.Thread(
            target=self._http.serve_forever,
            kwargs={"poll_interval": 0.2},
            name="HMIImageHTTP",
            daemon=True,
        )
        self.port = self._http.server_address[1]

    def _fixed_image(self):
        return self.fixed.get_jpeg() if self.fixed else None

    def start(self):
        if self.fixed:
            self.fixed.start()
        if self.mobile:
            self.mobile.start()
        self._thread.start()
        print(f"[HMI] Snapshots disponibles en HTTP :{self.port}/fija.jpg, /movil.jpg y /estado")

    def shutdown(self):
        self._http.shutdown()
        self._http.server_close()
        if self.fixed:
            self.fixed.stop()
        if self.mobile:
            self.mobile.stop()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
