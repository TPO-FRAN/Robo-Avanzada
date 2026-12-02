"""Interfaz exclusiva de la cámara móvil del brazo del rover.

No abre cámaras por defecto: el consumidor debe indicar explícitamente
--usb (índice/ruta) o --csi (índice Picamera2). La cámara de navegación
no se busca ni se controla desde este módulo.
"""
from __future__ import annotations

from pathlib import Path
from typing import Optional, Union

import cv2
import numpy as np


class CamaraMovil:
    """Unifica la lectura de cámara USB (V4L2/OpenCV) o CSI (Picamera2)."""

    def __init__(self, *, usb: Optional[Union[int, str]] = None,
                 csi: Optional[int] = None, ancho: int = 640,
                 alto: int = 480) -> None:
        if (usb is None) == (csi is None):
            raise ValueError("Debes seleccionar exactamente una fuente: usb o csi.")
        if ancho <= 0 or alto <= 0:
            raise ValueError("La resolución debe ser positiva.")
        self.usb = usb
        self.csi = csi
        self.ancho = ancho
        self.alto = alto
        self._cap = None
        self._picam = None

    def iniciar(self) -> None:
        if self._cap is not None or self._picam is not None:
            return
        if self.usb is not None:
            source = int(self.usb) if isinstance(self.usb,str) and self.usb.isdecimal() else self.usb
            # No recurrir automáticamente a otra cámara si falla la seleccionada.
            self._cap = cv2.VideoCapture(source)
            if not self._cap.isOpened():
                self._cap.release()
                self._cap = None
                raise RuntimeError(f"No se pudo abrir la cámara USB seleccionada: {source!r}")
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.ancho)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.alto)
            try:
                self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
        else:
            try:
                from picamera2 import Picamera2
            except ImportError as exc:
                raise RuntimeError("Picamera2 no está disponible. Instala python3-picamera2 en Raspberry Pi OS.") from exc
            # Aquí el índice también se selecciona explícitamente.
            picam = Picamera2(camera_num=self.csi)
            try:
                cfg = picam.create_video_configuration(
                    main={"size": (self.ancho, self.alto), "format": "RGB888"}
                )
                picam.configure(cfg)
                picam.start()
            except Exception:
                picam.close()
                raise
            self._picam = picam

    def leer(self) -> np.ndarray:
        if self._cap is not None:
            ok, frame = self._cap.read()
            if not ok or frame is None:
                raise RuntimeError("No se recibió un fotograma de la cámara USB seleccionada.")
            return frame
        if self._picam is not None:
            frame = self._picam.capture_array("main")
            if frame is None or frame.size == 0:
                raise RuntimeError("No se recibió un fotograma de la cámara CSI seleccionada.")
            # Picamera2 con RGB888 devuelve un arreglo apto para el flujo OpenCV.
            return frame
        raise RuntimeError("La cámara todavía no se ha iniciado.")

    def cerrar(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        if self._picam is not None:
            self._picam.stop()
            self._picam.close()
            self._picam = None

    def __enter__(self) -> "CamaraMovil":
        self.iniciar()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.cerrar()
