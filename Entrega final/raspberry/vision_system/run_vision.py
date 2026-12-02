"""Modo vision INDEPENDIENTE: conserva respaldo UDP:2223 y añade stream HTTP :8080 para HMI.

IMPORTANTE: No ejecutar simultáneamente con el modo autónomo (main.py):
ambos comparten la UART física del ESP32. La cámara de navegación no se abre.

Arranque: cd 'Entrega final/raspberry'; python -m vision_system.run_vision --port 2223
HMI / Cliente: python 'Entrega final/laptop/main.py' --ip IP_RPI --port 2223
"""
from __future__ import annotations

import argparse
from pathlib import Path
import queue
import socket
import threading
import sys

from .config import read_configured_camera
from .manager import VisionManager


class VisionOnlyServer:
    """Servidor UDP independiente que conserva comandos manuales y añade visión."""

    def __init__(
        self,
        controller,
        bind_ip='0.0.0.0',
        port=2223,
        frame_provider=None,
        camera_override=None,
    ):
        self.controller = controller
        self.stop_event = threading.Event()
        self.queue: queue.Queue[tuple[str, tuple[str, int]]] = queue.Queue()
        self.address_lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.last_client = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Puerto diferente al servidor autónomo (2222).
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.25)
        self.vision = VisionManager(
            controller,
            notify=self.send,
            frame_provider=frame_provider,
            camera_override=camera_override,
        )
        self.controller.set_async_callback(self._forward_hardware_event)
        self.listener = threading.Thread(target=self._listener, name='VisionUDPListener', daemon=True)
        self.dispatcher = threading.Thread(target=self._dispatcher, name='VisionUDPDispatcher', daemon=True)
        self.port = self.sock.getsockname()[1]

    def send(self, message: str, address):
        if not address:
            return
        with self.send_lock:
            try:
                self.sock.sendto(str(message).encode('utf-8'), address)
            except OSError:
                if not self.stop_event.is_set():
                    print('[VISION UDP] Error enviando respuesta', file=sys.stderr)

    def _forward_hardware_event(self, message):
        with self.address_lock:
            address = self.last_client
        self.send(message, address)

    def _discard_pending(self):
        while True:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                break
            else:
                self.queue.task_done()

    def _listener(self):
        while not self.stop_event.is_set():
            try:
                packet, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                if self.stop_event.is_set():
                    break
                continue
            cmd = packet.decode('utf-8', errors='replace').strip()
            if not cmd:
                continue
            with self.address_lock:
                self.last_client = addr
            if self.controller.is_emergency_stop(cmd):
                # Cancela cualquier ajuste YA; el dispatcher manda ALTO al firmware.
                self.vision.cancel('ALTO solicitado por operador')
                self._discard_pending()
                self.queue.put((cmd, addr))
                continue
            # Invalida un ajuste cuando llegan comandos manuales de motores o servos.
            first = cmd.split()[0].upper()
            if first not in {'AJUSTAR','CAPTURAR','CANCELAR','VISION_ESTADO','ESTADO','STATUS','PING'}:
                self.vision.cancel('Comando manual recibido')
            self.queue.put((cmd, addr))

    def _dispatcher(self):
        while not self.stop_event.is_set():
            try:
                cmd, addr = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if self.vision.accepts_command(cmd):
                    reply = self.vision.handle_command(cmd, addr)
                elif cmd.strip().upper() == 'PING':
                    reply = f'[VISION] Raspberry conectada en modo vision independiente (Visión={self.vision.state.value})'
                else:
                    # La misma instancia de control físico original. NO abre UART adicional.
                    reply = self.controller.execute_command(cmd, defer_events=True)
                self.send(reply, addr)
            except Exception as exc:
                self.send(f'[ERROR] {type(exc).__name__}: {exc}', addr)
            finally:
                try:
                    self.controller.flush_deferred_events()
                except Exception:
                    pass
                self.queue.task_done()

    def start(self):
        self.listener.start()
        self.dispatcher.start()
        print(f'[VISION] Modo independiente en UDP :{self.port}')
        print('[VISION] NO ejecutes main.py al mismo tiempo: ambos usan el ESP32')

    def shutdown(self):
        self.stop_event.set()
        self.vision.shutdown()
        try:
            self.controller.execute_command('ALTO')
        except Exception:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        for th in (self.listener, self.dispatcher):
            if th.is_alive():
                th.join(timeout=1.0)


def main():
    parser = argparse.ArgumentParser(description='Visión independiente de Robo-Avanzada + stream HTTP para HMI')
    parser.add_argument('--ip', default='0.0.0.0', help='IP de escucha UDP')
    parser.add_argument('--port', type=int, default=2223, help='Puerto distinto del autónomo (2222)')
    parser.add_argument('--serial-port', default=None, help='Puerto ESP32, opcional (p.ej. /dev/ttyUSB0)')
    parser.add_argument('--hmi-ip', default='0.0.0.0', help='IP HTTP para snapshots de HMI')
    parser.add_argument('--hmi-port', type=int, default=8080, help='Puerto HTTP para HMI (default: 8080)')
    parser.add_argument('--no-hmi', action='store_true', help='Desactiva snapshots HTTP')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--mobile-usb', default=None, help='Ruta/índice USB de cámara del brazo')
    source.add_argument('--mobile-csi', type=int, default=None, help='Índice CSI Picamera2 del brazo')
    args = parser.parse_args()

    rasp_dir = str(Path(__file__).resolve().parents[1])
    if rasp_dir not in sys.path:
        sys.path.insert(0, rasp_dir)

    from control import RoverController, SERIAL_PORT, BAUD_RATE

    mobile_usb, mobile_csi = args.mobile_usb, args.mobile_csi
    if mobile_usb is None and mobile_csi is None:
        mobile_usb, mobile_csi = read_configured_camera()
    camera_override = (
        ('usb', mobile_usb)
        if mobile_usb is not None
        else (('csi', mobile_csi) if mobile_csi is not None else None)
    )

    controller = RoverController(serial_port=args.serial_port or SERIAL_PORT, baud=BAUD_RATE)
    server = None
    hmi = None
    try:
        if not controller.start():
            raise RuntimeError('ESP32 no disponible. Deten main.py y verifica la UART; sin hardware no se inicia el modo visión.')

        arm_hub = None
        if not args.no_hmi and (mobile_usb is not None or mobile_csi is not None):
            from hmi_stream import ArmVisionCameraHub

            arm_hub = ArmVisionCameraHub(usb=mobile_usb, csi=mobile_csi, vision_enabled=True)

        server = VisionOnlyServer(
            controller,
            bind_ip=args.ip,
            port=args.port,
            frame_provider=arm_hub.wait_next_raw_frame if arm_hub is not None else None,
            camera_override=camera_override,
        )
        if arm_hub is not None:
            arm_hub.set_vision_manager(server.vision)

        if not args.no_hmi:
            try:
                from hmi_stream import HMIImageServer

                hmi = HMIImageServer(
                    rover_udp_server=None,
                    ip=args.hmi_ip,
                    port=args.hmi_port,
                    arm_hub=arm_hub,
                    vision_enabled=True,
                    vision_manager=server.vision,
                )
            except OSError as exc:
                print(f'[HMI] No se pudo abrir el puerto HTTP {args.hmi_port}: {exc}')
                print('[HMI] El modo visión UDP seguirá funcionando sin stream HTTP.')
                server.vision.set_frame_provider(None, camera_override)

        server.start()
        if hmi is not None:
            hmi.start()
        print('[VISION] Usa el cliente o HMI con --port', args.port)
        while True:
            server.stop_event.wait(0.5)
            if server.stop_event.is_set():
                break
    except KeyboardInterrupt:
        print('\n[VISION] Cerrando modo visión...')
    finally:
        if server is not None:
            server.shutdown()
        else:
            try:
                controller.execute_command('ALTO')
            except Exception:
                pass
        if hmi is not None:
            hmi.shutdown()
        controller.stop()


if __name__ == '__main__':
    main()
