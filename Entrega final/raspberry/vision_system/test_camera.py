"""Prueba aislada de la cámara móvil; no acciona el rover ni los servos.

Ejemplos (ejecutar desde la carpeta raspberry):
  python3 -m vision_system.test_camera --list
  python3 -m vision_system.test_camera --usb /dev/video2
  python3 -m vision_system.test_camera --csi 1
  python3 -m vision_system.test_camera --csi 1 --headless --frames 30 --save
"""
from __future__ import annotations

import argparse
import glob
from datetime import datetime
from pathlib import Path

import cv2

from .camera_mobile import CamaraMovil

OUTPUT_DIR = Path(__file__).resolve().parent / "pruebas_camara"


def mostrar_camaras() -> None:
    print("\nDispositivos de video Linux (no se abrirá ninguno):")
    devices = sorted(glob.glob("/dev/video*"))
    print("  " + (", ".join(devices) if devices else "No encontrados"))
    by_id = sorted(glob.glob("/dev/v4l/by-id/*"))
    if by_id:
        print("\nRutas USB persistentes /dev/v4l/by-id:")
        for item in by_id:
            print(f"  {item} -> {Path(item).resolve()}")
    print("\nCámaras CSI según Picamera2:")
    try:
        from picamera2 import Picamera2
        cameras = Picamera2.global_camera_info()
        if not cameras:
            print("  No detectadas")
        for idx, info in enumerate(cameras):
            print(f"  Índice {idx}: {info}")
    except ImportError:
        print("  Picamera2 no instalado en este intérprete")
    except Exception as exc:
        print(f"  No se pudieron consultar las CSI: {exc}")
    print("\nIMPORTANTE: identifica cuál está montada en el brazo antes de abrirla.")


def guardar(frame) -> Path:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")[:-3]
    path = OUTPUT_DIR / f"TEST_CAMARA_MOVIL_{stamp}.jpg"
    if not cv2.imwrite(str(path), frame):
        raise RuntimeError(f"No fue posible guardar la imagen en {path}")
    print(f"[FOTO] {path}")
    return path


def dibujar_centro(frame):
    salida = frame.copy()
    h, w = salida.shape[:2]
    cx, cy = w // 2, h // 2
    cv2.line(salida, (cx-20, cy), (cx+20, cy), (0, 255, 0), 2)
    cv2.line(salida, (cx, cy-20), (cx, cy+20), (0, 255, 0), 2)
    cv2.putText(salida, f"CAMARA MOVIL | Centro ({cx}, {cy})", (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return salida


def main() -> None:
    parser = argparse.ArgumentParser(description="Prueba SEGURA de cámara móvil: selección obligatoria")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--list", action="store_true", help="Lista dispositivos SIN abrir cámaras")
    group.add_argument("--usb", metavar="RUTA_O_INDICE", help="Ej. /dev/video2 o 1")
    group.add_argument("--csi", type=int, metavar="INDICE", help="Índice CSI explícito de Picamera2")
    parser.add_argument("--ancho", type=int, default=640)
    parser.add_argument("--alto", type=int, default=480)
    parser.add_argument("--headless", action="store_true", help="Sin ventana (SSH sin escritorio)")
    parser.add_argument("--frames", type=int, default=0, help="N.º fotogramas (0=sin límite en modo ventana)")
    parser.add_argument("--save", action="store_true", help="Guarda una foto al finalizar")
    args = parser.parse_args()
    if args.list:
        mostrar_camaras()
        return

    if args.usb is not None:
        usb = int(args.usb) if args.usb.isdecimal() else args.usb
    else:
        usb = None
    frames_max = args.frames if args.frames > 0 else (30 if args.headless else 0)
    ultima = None
    contador = 0

    print("[INICIO] Solo cámara móvil seleccionada. Ningún motor/servo será accionado.")
    try:
        with CamaraMovil(usb=usb, csi=args.csi, ancho=args.ancho, alto=args.alto) as camara:
            while True:
                ultima = camara.leer()
                contador += 1
                if not args.headless:
                    vista = dibujar_centro(ultima)
                    try:
                        cv2.imshow("Prueba camara movil | s: guardar | q: salir", vista)
                        key = cv2.waitKey(1) & 0xFF
                    except cv2.error as exc:
                        raise RuntimeError("No hay pantalla disponible. Ejecuta con --headless --save") from exc
                    if key == ord("s"):
                        guardar(ultima)
                    elif key in (ord("q"), 27):
                        break
                if frames_max and contador >= frames_max:
                    break
    finally:
        if not args.headless:
            cv2.destroyAllWindows()

    print(f"[OK] Se leyeron {contador} fotogramas.")
    if args.save and ultima is not None:
        guardar(ultima)


if __name__ == "__main__":
    main()
