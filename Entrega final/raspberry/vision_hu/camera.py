"""Interfaz de captura de cámara USB (V4L2/OpenCV) o CSI (Picamera2) para vision_hu."""
from __future__ import annotations

from typing import Optional, Union

import cv2
import numpy as np


class CameraDevice:
    """Unifica la lectura de cámara USB (OpenCV) o CSI (Picamera2)."""

    def __init__(
        self,
        *,
        usb: Optional[Union[int, str]] = None,
        csi: Optional[int] = None,
        ancho: int = 640,
        alto: int = 480,
    ) -> None:
        if (usb is None) == (csi is None):
            raise ValueError("Debes seleccionar exactamente una fuente: usb o csi.")
        if ancho <= 0 or alto <= 0:
            raise ValueError("La resolución debe ser positiva.")
        self.usb = usb
        self.csi = csi
        self.ancho = int(ancho)
        self.alto = int(alto)
        self._cap = None
        self._picam = None

    def iniciar(self) -> None:
        if self._cap is not None or self._picam is not None:
            return
        if self.usb is not None:
            source = int(self.usb) if isinstance(self.usb, str) and self.usb.isdecimal() else self.usb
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
                raise RuntimeError(
                    "Picamera2 no está disponible. Instala python3-picamera2 en Raspberry Pi OS."
                ) from exc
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

    def __enter__(self) -> "CameraDevice":
        self.iniciar()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.cerrar()
