#!/usr/bin/env python3
"""HTTP de solo lectura para la HMI.

/fija.jpg reutiliza el JPEG que ya recibe server.py desde CamaraBueno.py
por TCP:6000. /movil.jpg lee la cámara del brazo solo si se seleccionó
explícitamente --mobile-usb o --mobile-csi. No transmite comandos ni toca UART.
"""
from __future__ import annotations

import base64
import binascii
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


class MobileCameraReader:
    """Único propietario de la cámara móvil durante el modo normal (main.py)."""

    def __init__(self, *, usb=None, csi=None, width=640, height=480):
        self.usb, self.csi = usb, csi
        self.width, self.height = width, height
        self._frame = None
        self._timestamp = 0.0
        self._error = "Cámara móvil todavía no iniciada"
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._capture_loop, name="HMIMobileCamera", daemon=True)

    def start(self):
        self._thread.start()

    def get_jpeg(self):
        with self._lock:
            if self._frame is None or time.monotonic() - self._timestamp > 2.0:
                return None
            return self._frame

    def get_error(self):
        with self._lock:
            return self._error

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)

    def _capture_loop(self):
        # Importaciones tardías: la cámara es opcional; la HMI fija no necesita OpenCV.
        try:
            import cv2
            from vision_system.camera_mobile import CamaraMovil
        except Exception as exc:
            with self._lock:
                self._error = f"Faltan dependencias de la cámara móvil: {exc}"
            return

        while not self._stop.is_set():
            try:
                with CamaraMovil(usb=self.usb, csi=self.csi,
                                 ancho=self.width, alto=self.height) as camera:
                    with self._lock:
                        self._error = ""
                    while not self._stop.is_set():
                        frame = camera.leer()
                        # Picamera2 configurada en RGB888: OpenCV/JPEG espera BGR.
                        if self.csi is not None:
                            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                        ok, encoded = cv2.imencode(
                            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75]
                        )
                        if not ok:
                            raise RuntimeError("No se pudo codificar fotograma JPEG")
                        with self._lock:
                            self._frame = encoded.tobytes()
                            self._timestamp = time.monotonic()
                        # Limita codificación para dejar CPU disponible al control A*.
                        self._stop.wait(0.08)
            except Exception as exc:
                with self._lock:
                    self._frame = None
                    self._error = str(exc)
                print(f"[HMI MÓVIL] {exc}. Reintentando...")
                self._stop.wait(2.0)


class HMIImageServer:
    """Exporta dos snapshots HTTP sin modificar el protocolo del rover."""

    def __init__(self, rover_udp_server, *, ip="0.0.0.0", port=8080,
                 mobile_usb=None, mobile_csi=None):
        self.rover = rover_udp_server
        self.mobile = None
        if mobile_usb is not None or mobile_csi is not None:
            self.mobile = MobileCameraReader(usb=mobile_usb, csi=mobile_csi)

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
                elif path == "/movil.jpg":
                    payload = owner.mobile.get_jpeg() if owner.mobile else None
                elif path in ("/", "/estado"):
                    pose = owner.rover.get_camera_pose()
                    result = {
                        "fija_conectada": bool(pose.get("connected")),
                        "fija_actualizada": pose.get("age_s", 999.0) < 2.0,
                        "movil_configurada": owner.mobile is not None,
                        "movil_error": owner.mobile.get_error() if owner.mobile else
                                       "Configura --mobile-usb o --mobile-csi",
                        "endpoints": ["/fija.jpg", "/movil.jpg"],
                    }
                    self._send(200, json.dumps(result, ensure_ascii=False).encode("utf-8"),
                               "application/json; charset=utf-8")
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
            target=self._http.serve_forever, kwargs={"poll_interval": 0.2},
            name="HMIImageHTTP", daemon=True
        )
        self.port = self._http.server_address[1]

    def _fixed_image(self):
        pose = self.rover.get_camera_pose()
        if not pose.get("connected") or pose.get("age_s", 999) > 2.0:
            return None
        text = self.rover.get_latest_image_b64()
        if not text or not isinstance(text, str):
            return None
        try:
            # Admite base64 puro o data:image/jpeg;base64,...
            text = text.split(",", 1)[-1] if text.startswith("data:") else text
            image = base64.b64decode(text, validate=False)
            # El emisor CamaraBueno debe enviar JPEG (no un PNG codificado).
            return image if image.startswith(b"\xff\xd8\xff") else None
        except (ValueError, binascii.Error):
            return None

    def start(self):
        if self.mobile:
            self.mobile.start()
        self._thread.start()
        print(f"[HMI] Snapshots disponibles en HTTP :{self.port}/fija.jpg y /movil.jpg")

    def shutdown(self):
        self._http.shutdown()
        self._http.server_close()
        if self.mobile:
            self.mobile.stop()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
