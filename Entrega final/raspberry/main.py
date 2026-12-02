#!/usr/bin/env python3
"""
raspberry/main.py — Orquestador principal del rover (Entrega final).

Conserva el control original UART + UDP:2222 + ArUco TCP:6000.
Integra el hub de cámara móvil del brazo con vision_system y snapshots HTTP
para visualizar la cámara inferior USB y la del brazo en laptop/main.py.
"""
import argparse
import sys
import time

from control import RoverController, SERIAL_PORT, BAUD_RATE
from server import UDPRoverServer, UDP_IP, UDP_PORT, CAMERA_TCP_PORT
from hmi_stream import ArmVisionCameraHub, HMIImageServer

DEFAULT_FIXED_USB = "/dev/v4l/by-id/usb-Image+_UGREEN_Camera_4K_LL-0000000001-video-index0"
DEFAULT_MOBILE_USB = "/dev/v4l/by-id/usb-BC-250219-ZW_USB_Camera_01.00.00-video-index0"
_DEFAULT = object()
_DISABLED_CAMERA_VALUES = frozenset({"", "none", "off", "false", "disabled", "no"})


def resolve_camera_sources(
    fixed_usb=_DEFAULT,
    mobile_usb=_DEFAULT,
    mobile_csi=None,
    *,
    configured_reader=None,
):
    """Resuelve las fuentes de cámara fija y móvil aplicando defaults persistentes si no se especifican."""
    if fixed_usb is _DEFAULT:
        resolved_fixed = DEFAULT_FIXED_USB
    elif fixed_usb is None or str(fixed_usb).strip().lower() in _DISABLED_CAMERA_VALUES:
        resolved_fixed = None
    else:
        resolved_fixed = fixed_usb

    if mobile_csi is not None:
        resolved_mobile_usb, resolved_mobile_csi = None, mobile_csi
    elif mobile_usb is None or (
        mobile_usb is not _DEFAULT and str(mobile_usb).strip().lower() in _DISABLED_CAMERA_VALUES
    ):
        resolved_mobile_usb, resolved_mobile_csi = None, None
    elif mobile_usb is not _DEFAULT:
        resolved_mobile_usb, resolved_mobile_csi = mobile_usb, None
    else:
        cfg_usb, cfg_csi = None, None
        reader = configured_reader
        if reader is None:
            try:
                from vision_system.config import read_configured_camera

                reader = read_configured_camera
            except Exception:
                reader = None
        if reader is not None:
            try:
                cfg_usb, cfg_csi = reader()
            except Exception:
                cfg_usb, cfg_csi = None, None
        if cfg_usb is not None or cfg_csi is not None:
            resolved_mobile_usb, resolved_mobile_csi = cfg_usb, cfg_csi
        else:
            resolved_mobile_usb, resolved_mobile_csi = DEFAULT_MOBILE_USB, None

    return resolved_fixed, resolved_mobile_usb, resolved_mobile_csi


class RoverApplication:
    def __init__(
        self,
        udp_ip: str = UDP_IP,
        udp_port: int = UDP_PORT,
        camera_port: int = CAMERA_TCP_PORT,
        serial_port: str = SERIAL_PORT,
        baudrate: int = BAUD_RATE,
        hmi_ip: str = "0.0.0.0",
        hmi_port: int = 8080,
        mobile_usb=_DEFAULT,
        mobile_csi=None,
        no_hmi: bool = False,
        enable_vision: bool = True,
        fixed_usb=_DEFAULT,
    ):
        if hasattr(sys.stdout, "reconfigure"):
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")

        fixed_usb, mobile_usb, mobile_csi = resolve_camera_sources(
            fixed_usb, mobile_usb, mobile_csi
        )

        self.fixed_usb = fixed_usb
        self.mobile_usb = mobile_usb
        self.mobile_csi = mobile_csi
        self.enable_vision = bool(enable_vision)

        self.controller = RoverController(serial_port=serial_port, baud=baudrate)
        self.server = UDPRoverServer(
            controller=self.controller,
            udp_ip=udp_ip,
            udp_port=udp_port,
            camera_port=camera_port,
        )

        camera_override = (
            ("usb", mobile_usb)
            if mobile_usb is not None
            else (("csi", mobile_csi) if mobile_csi is not None else None)
        )

        self.arm_hub = None
        if not no_hmi and (mobile_usb is not None or mobile_csi is not None):
            self.arm_hub = ArmVisionCameraHub(
                usb=mobile_usb,
                csi=mobile_csi,
                vision_enabled=self.enable_vision,
            )

        self.vision_manager = None
        if self.enable_vision:
            try:
                from vision_system.manager import VisionManager

                self.vision_manager = VisionManager(
                    self.controller,
                    notify=self.server.send_udp,
                    frame_provider=self.arm_hub.wait_next_raw_frame
                    if self.arm_hub is not None
                    else None,
                    camera_override=camera_override,
                )
                self.server.set_vision_manager(self.vision_manager)
                if self.arm_hub is not None:
                    self.arm_hub.set_vision_manager(self.vision_manager)
            except Exception as exc:
                print(f"[VISION] Módulo de visión no disponible: {exc}")

        self.hmi = None
        if not no_hmi:
            try:
                self.hmi = HMIImageServer(
                    self.server,
                    ip=hmi_ip,
                    port=hmi_port,
                    arm_hub=self.arm_hub,
                    fixed_usb=fixed_usb,
                    vision_enabled=self.enable_vision,
                    vision_manager=self.vision_manager,
                )
            except OSError as exc:
                print(f"[HMI] No se pudo abrir el puerto HTTP {hmi_port}: {exc}")
                print("[HMI] El control del rover seguirá funcionando sin imágenes.")
                self.arm_hub = None
                if self.vision_manager is not None:
                    self.vision_manager.set_frame_provider(None, camera_override)

    def run(self):
        cam_desc = (
            f"USB ({self.mobile_usb})"
            if self.mobile_usb is not None
            else (f"CSI ({self.mobile_csi})" if self.mobile_csi is not None else "sin configurar")
        )
        vis_desc = "ACTIVA (AJUSTAR/CAPTURAR)" if self.vision_manager else "INACTIVA"
        print("=" * 68)
        print("  ROVER CONTROL SYSTEM — RASPBERRY PI 5 (Entrega Final)")
        print("  ESP32 DevKit | GY-511 | 2x HC-SR04 | Brazo 2 GDL")
        print(f"  Navegación: MANU / AUTO | ArUco TCP:{self.server.camera_port} + A*")
        print(f"  Cámara fija inferior: {self.fixed_usb or 'sin configurar'}")
        print(f"  Cámara móvil: {cam_desc} | Visión: {vis_desc}")
        print(f"  Comandos: UDP:{self.server.udp_port}")
        print("=" * 68)

        try:
            self.controller.start()
            self.server.start()
            if self.hmi:
                self.hmi.start()
            print("[MAIN] Sistema funcionando. Ctrl+C para apagar.\n")
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\n[MAIN] Interrupción detectada. Deteniendo rover...")
        finally:
            # Prioridad: detener movimiento ANTES de cerrar servicios.
            try:
                self.controller.execute_command("STOP")
            except Exception:
                pass
            if self.vision_manager:
                self.vision_manager.shutdown()
            if self.hmi:
                self.hmi.shutdown()
            self.server.shutdown()
            self.controller.stop()
            print("[MAIN] Apagado completo.")


def main():
    parser = argparse.ArgumentParser(description="Servidor del rover + visión móvil + HMI")
    parser.add_argument("--udp-ip", default=UDP_IP)
    parser.add_argument("--udp-port", type=int, default=UDP_PORT)
    parser.add_argument("--camera-port", type=int, default=CAMERA_TCP_PORT)
    parser.add_argument("--serial-port", default=SERIAL_PORT)
    parser.add_argument("--baudrate", type=int, default=BAUD_RATE)
    parser.add_argument("--hmi-ip", default="0.0.0.0", help="IP HTTP para snapshots (LAN)")
    parser.add_argument("--hmi-port", type=int, default=8080)
    parser.add_argument("--no-hmi", action="store_true", help="Desactiva snapshots HTTP")
    parser.add_argument(
        "--no-vision",
        action="store_true",
        help="Desactiva visión y overlay en la cámara del brazo (solo video crudo)",
    )
    parser.add_argument(
        "--fixed-usb",
        default=_DEFAULT,
        help=(
            f"Ruta/índice USB de la cámara inferior (por defecto UGREEN {DEFAULT_FIXED_USB}; "
            "usa 'none' para desactivar)"
        ),
    )
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--mobile-usb",
        default=_DEFAULT,
        help=(
            f"Ruta/índice USB de cámara del brazo (por defecto {DEFAULT_MOBILE_USB}; "
            "usa 'none' para desactivar)"
        ),
    )
    source.add_argument(
        "--mobile-csi",
        type=int,
        default=None,
        help="Índice Picamera2 de cámara del brazo, ej. 0",
    )
    args = parser.parse_args()

    app = RoverApplication(
        udp_ip=args.udp_ip,
        udp_port=args.udp_port,
        camera_port=args.camera_port,
        serial_port=args.serial_port,
        baudrate=args.baudrate,
        hmi_ip=args.hmi_ip,
        hmi_port=args.hmi_port,
        mobile_usb=args.mobile_usb,
        fixed_usb=args.fixed_usb,
        mobile_csi=args.mobile_csi,
        no_hmi=args.no_hmi,
        enable_vision=not args.no_vision,
    )
    app.run()


if __name__ == "__main__":
    main()
