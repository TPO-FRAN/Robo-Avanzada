#!/usr/bin/env python3
"""
raspberry/main.py — Orquestador principal del rover (Entrega final).

Conserva el control original UART + UDP:2222 + ArUco TCP:6000.
Añade snapshots HTTP para visualizar cámaras en laptop/main.py.
"""
import argparse
import sys
import time

from control import RoverController, SERIAL_PORT, BAUD_RATE
from server import UDPRoverServer, UDP_IP, UDP_PORT, CAMERA_TCP_PORT
from hmi_stream import HMIImageServer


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
        mobile_usb=None,
        mobile_csi=None,
        no_hmi: bool = False,
    ):
        if hasattr(sys.stdout, "reconfigure"):
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        self.controller = RoverController(serial_port=serial_port, baud=baudrate)
        self.server = UDPRoverServer(
            controller=self.controller,
            udp_ip=udp_ip,
            udp_port=udp_port,
            camera_port=camera_port,
        )
        self.hmi = None
        if not no_hmi:
            try:
                self.hmi = HMIImageServer(
                    self.server, ip=hmi_ip, port=hmi_port,
                    mobile_usb=mobile_usb, mobile_csi=mobile_csi,
                )
            except OSError as exc:
                print(f"[HMI] No se pudo abrir el puerto HTTP {hmi_port}: {exc}")
                print("[HMI] El control del rover seguirá funcionando sin imágenes.")

    def run(self):
        print("=" * 68)
        print("  ROVER CONTROL SYSTEM — RASPBERRY PI 5 (Entrega Final)")
        print("  ESP32 DevKit | GY-511 | 2x HC-SR04 | Brazo 2 GDL")
        print(f"  Navegación: MANU / AUTO | ArUco TCP:{self.server.camera_port} + A*")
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
            if self.hmi:
                self.hmi.shutdown()
            self.server.shutdown()
            self.controller.stop()
            print("[MAIN] Apagado completo.")


def main():
    parser = argparse.ArgumentParser(description="Servidor del rover + imágenes para HMI")
    parser.add_argument("--udp-ip", default=UDP_IP)
    parser.add_argument("--udp-port", type=int, default=UDP_PORT)
    parser.add_argument("--camera-port", type=int, default=CAMERA_TCP_PORT)
    parser.add_argument("--serial-port", default=SERIAL_PORT)
    parser.add_argument("--baudrate", type=int, default=BAUD_RATE)
    parser.add_argument("--hmi-ip", default="0.0.0.0", help="IP HTTP para snapshots (LAN)")
    parser.add_argument("--hmi-port", type=int, default=8080)
    parser.add_argument("--no-hmi", action="store_true", help="Desactiva snapshots HTTP")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--mobile-usb", default=None,
                        help="Ruta/índice USB de cámara del brazo, ej. /dev/video0")
    source.add_argument("--mobile-csi", type=int, default=None,
                        help="Índice Picamera2 de cámara del brazo, ej. 0")
    args = parser.parse_args()

    app = RoverApplication(
        udp_ip=args.udp_ip, udp_port=args.udp_port,
        camera_port=args.camera_port, serial_port=args.serial_port,
        baudrate=args.baudrate, hmi_ip=args.hmi_ip,
        hmi_port=args.hmi_port, mobile_usb=args.mobile_usb,
        mobile_csi=args.mobile_csi, no_hmi=args.no_hmi,
    )
    app.run()


if __name__ == "__main__":
    main()
