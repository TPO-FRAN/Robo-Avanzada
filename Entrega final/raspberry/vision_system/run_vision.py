"""Modo vision INDEPENDIENTE: NO MODIFICA main.py/server.py/client.py/control.py.

IMPORTANTE: No ejecutar simultáneamente con el modo autónomo (main.py):
ambos comparten la UART física del ESP32. La cámara de navegación no se abre.

Arranque: cd 'Entrega final/raspberry'; python -m vision_system.run_vision --port 2223
Cliente original: python 'Entrega final/laptop/client.py' --ip IP_RPI --port 2223
"""
from __future__ import annotations

import argparse
import queue
import socket
import threading
import sys

from .manager import VisionManager


class VisionOnlyServer:
    """Servidor UDP independiente que conserva comandos manuales y añade visión.

    El código de servidor de modo autónomo nunca se modifica.
    """
    def __init__(self, controller, bind_ip='0.0.0.0', port=2223):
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
        self.vision = VisionManager(controller, notify=self.send)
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
                    reply = '[VISION] Raspberry conectada en modo vision independiente'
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
    parser = argparse.ArgumentParser(description='Visión independiente de Robo-Avanzada, sin cambios a autonoma')
    parser.add_argument('--ip', default='0.0.0.0', help='IP de escucha UDP')
    parser.add_argument('--port', type=int, default=2223, help='Puerto distinto del autónomo (2222)')
    parser.add_argument('--serial-port', default=None, help='Puerto ESP32, opcional (p.ej. /dev/ttyUSB0)')
    args = parser.parse_args()
    from control import RoverController, SERIAL_PORT, BAUD_RATE
    controller = RoverController(serial_port=args.serial_port or SERIAL_PORT, baud=BAUD_RATE)
    server = None
    try:
        if not controller.start():
            raise RuntimeError('ESP32 no disponible. Deten main.py y verifica la UART; sin hardware no se inicia el modo visión.')
        server = VisionOnlyServer(controller, bind_ip=args.ip, port=args.port)
        server.start()
        print('[VISION] Usa el cliente original con --port', args.port)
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
        controller.stop()


if __name__ == '__main__':
    main()
