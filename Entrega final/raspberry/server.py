#!/usr/bin/env python3
"""
raspberry/server.py — Servidor Multi-Hilo UDP + TCP Cámara para Control del Rover (Entrega Final).

Arquitectura de comunicación y control:
  - Thread-1 (WiFiListener)      : Recibe comandos UDP del Cliente 1 (Laptop Control, puerto 2222)
                                   con preempción prioritaria para ALTO/STOP y retorno a MANU.
  - Thread-2 (CommandDispatcher) : Despacha comandos manuales hacia RoverController (control.py),
                                   gestiona el cambio de modo MANU (default) <-> AUTO y responde por UDP.
  - Thread-3 (CameraTCPListener) : Basado en Pruebas.py; escucha por TCP (puerto 6000) la conexión
                                   del Cliente 2 (CamaraBueno.py) recibiendo pose ArUco e imagen en JSON.
  - Thread-4 (AutonomousNavigator): Ejecutado bajo demanda en modo AUTO usando A* (navigation.py).
  - Async Event Push             : Reenvía eventos asíncronos de IMU, Ultrasónicos y Navegación AUTO
                                   al Cliente 1 vía UDP.
"""
import json
import math
import os
import queue
import socket
import threading
import time

from control import RoverController, SERIAL_PORT, BAUD_RATE
from navigation import AStarPlanner, AutonomousNavigator

UDP_IP          = "0.0.0.0"
UDP_PORT        = 2222
CAMERA_TCP_PORT = 6000
BUF_SIZE        = 2048
CAM_BUF_SIZE    = 65536
MAX_AUTO_WAYPOINTS = 3

# Comandos de tracción manual bloqueados mientras el modo AUTO está activo
_MANUAL_DRIVE_VERBS = frozenset({
    "ADELANTE", "FORWARD", "FWD", "AVANZAR", "MOVE-FORWARD", "MOVE",
    "ATRAS", "BACKWARD", "BWD", "RETROCEDER", "MOVE-BACKWARD",
    "GIRARD", "GIRARI", "TURN-RIGHT", "TURN-LEFT", "RIGHT", "LEFT", "TURN", "GIRAR",
    "GIROD", "GIROI",
})
_VISION_SAFE_VERBS = frozenset({
    "AJUSTAR", "CAPTURAR", "CANCELAR", "VISION_ESTADO",
    "PLANTILLA", "RECARGAR_PLANTILLAS", "ESTADO", "STATUS", "LEER", "READ", "PING",
})


def _disable_windows_udp_connreset(sock: socket.socket):
    """Prevents Windows Winsock ICMP Port-Unreachable (WinError 10054) from dropping UDP reads."""
    if os.name == "nt" and hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass


class UDPRoverServer:
    """
    Servidor híbrido UDP/TCP de la Raspberry Pi 5:
      - Coordina comandos manuales UDP (`WiFiListener` + `CommandDispatcher`).
      - Recibe telemetría visual TCP de `CamaraBueno.py` (`CameraTCPListener` en puerto 6000).
      - Orquesta el modo `MANU` (por defecto) y el modo autónomo `AUTO` con `AutonomousNavigator`.
    """
    def __init__(
        self,
        controller: RoverController,
        udp_ip: str = UDP_IP,
        udp_port: int = UDP_PORT,
        camera_port: int = CAMERA_TCP_PORT,
        planner: AStarPlanner | None = None,
        vision_manager=None,
    ):
        """Inicializa sockets UDP/TCP, estado de cámara, modo MANU por defecto e hilos trabajadores."""
        self.controller  = controller
        self.udp_ip      = udp_ip
        self.udp_port    = udp_port
        self.camera_port = camera_port
        self.vision_manager = vision_manager

        self._q: queue.Queue[tuple[str, tuple[str, int]]] = queue.Queue()
        self._stop = threading.Event()
        self._addr_lock = threading.Lock()
        self._tx_lock   = threading.Lock()
        self._last_client_addr: tuple[str, int] | None = None

        # Estado compartido del Cliente 2 (Cámara Aérea TCP:6000)
        self._cam_lock = threading.Lock()
        self._cam_connected = False
        self._latest_pose: dict = {"x": 0.0, "y": 0.0, "rotacion": 0.0, "detected": False}
        self._latest_image_b64: str | None = None
        self._last_pose_ts: float = 0.0

        # Modo de navegación activo ("MANU" por defecto, alternable con "AUTO")
        self._mode_lock = threading.Lock()
        self._nav_mode = "MANU"

        self._sock = self._open_udp(udp_ip, udp_port)
        self._cam_sock = self._open_camera_tcp(udp_ip, camera_port)

        self.controller.set_async_callback(self._push_async_event)
        self.navigator = AutonomousNavigator(
            controller=self.controller,
            pose_provider=self.get_camera_pose,
            notify_callback=self._push_async_event,
            planner=planner,
        )
        self.controller.set_hardware_event_listener(self.navigator.on_hardware_event)

        self._t1 = threading.Thread(
            target=self._wifi_listener_worker,
            daemon=True,
            name="WiFiListener",
        )
        self._t2 = threading.Thread(
            target=self._command_dispatcher_worker,
            daemon=True,
            name="CommandDispatcher",
        )
        self._t3 = threading.Thread(
            target=self._camera_tcp_listener_worker,
            daemon=True,
            name="CameraTCPListener",
        )

    def _open_udp(self, ip: str, port: int) -> socket.socket:
        """Abre y enlaza el socket UDP principal para comandos del Cliente 1."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        _disable_windows_udp_connreset(s)
        s.bind((ip, port))
        s.settimeout(0.5)
        print(f"[UDP ] Servidor enlazado en {ip}:{port}")
        return s

    def _open_camera_tcp(self, ip: str, port: int) -> socket.socket:
        """Abre y enlaza el socket TCP para recibir pose e imagen desde CamaraBueno.py."""
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((ip, port))
        s.listen(1)
        s.settimeout(0.5)
        print(f"[CAM ] Servidor TCP de cámara escuchando en {ip}:{port}")
        return s

    @property
    def nav_mode(self) -> str:
        """Retorna el modo de navegación activo ('MANU' o 'AUTO')."""
        with self._mode_lock:
            return self._nav_mode

    def get_camera_pose(self) -> dict:
        """Retorna de forma thread-safe la última pose ArUco recibida, estado de conexión y antigüedad."""
        with self._cam_lock:
            pose = dict(self._latest_pose)
            connected = self._cam_connected
            last_ts = self._last_pose_ts
        age_s = (time.monotonic() - last_ts) if last_ts > 0.0 else 999.0
        pose["connected"] = connected
        pose["age_s"] = age_s
        return pose

    def get_latest_image_b64(self) -> str | None:
        """Retorna el último frame JPEG en base64 enviado por CamaraBueno.py (sin decodificar)."""
        with self._cam_lock:
            return self._latest_image_b64

    def set_vision_manager(self, vision_manager):
        """Asocia o reemplaza el coordinador de visión de la cámara móvil."""
        self.vision_manager = vision_manager

    def send_udp(self, text: str, addr: tuple[str, int]):
        """Envía de forma thread-safe un mensaje UDP hacia un cliente específico."""
        self._send_udp(str(text), addr)

    def _flush_pending_commands(self):
        """Flushes unexecuted commands when an emergency STOP arrives."""
        flushed = 0
        while not self._q.empty():
            try:
                self._q.get_nowait()
                self._q.task_done()
                flushed += 1
            except queue.Empty:
                break
        if flushed > 0:
            print(f"[UDP PRIORITY] STOP descartó {flushed} comando(s) pendiente(s) en cola.")

    # ── Thread Workers ───────────────────────────────────────────────────────
    def _camera_tcp_listener_worker(self):
        """
        Hilo 3 (basado en Pruebas.py): acepta conexiones TCP de CamaraBueno.py en puerto 6000,
        lee líneas JSON delimitadas por '\\n' y actualiza la pose ArUco compartida.
        """
        print(f"[{threading.current_thread().name}] Esperando conexión de cámara en puerto {self.camera_port}...")
        while not self._stop.is_set():
            try:
                conn, addr = self._cam_sock.accept()
            except socket.timeout:
                continue
            except OSError as e:
                if not self._stop.is_set():
                    print(f"[CÁMARA ERR] {e}")
                break

            print(f"[CÁMARA] Conectado con {addr[0]}:{addr[1]}")
            conn.settimeout(0.5)
            with self._cam_lock:
                self._cam_connected = True

            buffer = ""
            try:
                while not self._stop.is_set():
                    try:
                        data = conn.recv(CAM_BUF_SIZE)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    if not data:
                        break

                    buffer += data.decode("utf-8", errors="ignore")
                    while "\n" in buffer:
                        line, buffer = buffer.split("\n", 1)
                        clean_line = line.strip()
                        if not clean_line:
                            continue
                        try:
                            payload = json.loads(clean_line)
                        except json.JSONDecodeError:
                            continue
                        if not isinstance(payload, dict):
                            continue

                        pose_in = payload.get("pose")
                        img_in = payload.get("image")
                        if isinstance(pose_in, dict):
                            with self._cam_lock:
                                self._latest_pose = {
                                    "x": float(pose_in.get("x", 0.0)),
                                    "y": float(pose_in.get("y", 0.0)),
                                    "rotacion": float(pose_in.get("rotacion", 0.0)),
                                    "detected": bool(pose_in.get("detected", False)),
                                }
                                if isinstance(img_in, str):
                                    self._latest_image_b64 = img_in
                                self._last_pose_ts = time.monotonic()
            finally:
                try:
                    conn.close()
                except Exception:
                    pass
                with self._cam_lock:
                    self._cam_connected = False
                    self._latest_pose = {"x": 0.0, "y": 0.0, "rotacion": 0.0, "detected": False}
                    self._latest_image_b64 = None
                if not self._stop.is_set():
                    print("[CÁMARA] Desconectada. Esperando reconexión...")
        print(f"[{threading.current_thread().name}] Detenido.")

    def _wifi_listener_worker(self):
        """Hilo 1: recibe datagramas UDP del Cliente 1 con preempción inmediata para STOP/MANU."""
        print(f"[{threading.current_thread().name}] Escuchando comandos UDP...")
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(BUF_SIZE)
                cmd = data.decode("utf-8", errors="replace").strip()
                if cmd:
                    with self._addr_lock:
                        self._last_client_addr = addr
                    print(f"[UDP RX] '{cmd}' desde {addr[0]}:{addr[1]}")
                    upper_cmd = cmd.upper()
                    first = cmd.replace(",", " ").split()[0].upper()
                    if self.controller.is_emergency_stop(cmd) or upper_cmd == "MANU":
                        self.navigator.cancel(stop_rover=False)
                        if self.vision_manager is not None:
                            self.vision_manager.cancel("ALTO/MANU solicitado por operador")
                        self._flush_pending_commands()
                    elif self.vision_manager is not None and first not in _VISION_SAFE_VERBS:
                        self.vision_manager.cancel("Comando manual o de navegación recibido")
                    self._q.put((cmd, addr))
            except (socket.timeout, ConnectionResetError):
                continue
            except OSError as e:
                if not self._stop.is_set():
                    print(f"[UDP ERR] {e}")
        print(f"[{threading.current_thread().name}] Detenido.")

    @staticmethod
    def _parse_xy_args(args: list[str]) -> tuple[float, float] | None:
        """Extrae coordenadas métricas `(x, y)` desde argumentos de comando."""
        pts = UDPRoverServer._parse_waypoints_args(args, max_points=1)
        return pts[0] if pts is not None else None

    @staticmethod
    def _parse_waypoints_args(
        args: list[str],
        max_points: int = MAX_AUTO_WAYPOINTS,
    ) -> list[tuple[float, float]] | None:
        """Extrae de 1 a `max_points` pares de coordenadas `(x, y)` en metros."""
        if not args or len(args) % 2 != 0 or len(args) > max_points * 2:
            return None
        waypoints: list[tuple[float, float]] = []
        try:
            for i in range(0, len(args), 2):
                x, y = float(args[i]), float(args[i + 1])
                if not (math.isfinite(x) and math.isfinite(y)):
                    return None
                waypoints.append((x, y))
            return waypoints
        except ValueError:
            return None

    def _handle_navigation_mode_command(self, cmd: str) -> str | None:
        """
        Procesa comandos de modo (`MANU`, `AUTO [x1 y1 ...]`, `META <x1> <y1> [...]`) y valida
        bloqueos de tracción manual cuando el modo `AUTO` está activo.
        Retorna el texto de respuesta si el comando fue gestionado, o `None` para flujo normal.
        """
        clean = " ".join(cmd.replace(",", " ").strip().split())
        if not clean:
            return None
        tokens = clean.split(" ")
        verb = tokens[0].replace("_", "-").upper()
        args = tokens[1:]

        if verb == "MANU":
            if args:
                return "[ERROR] Sintaxis invalida. Usa: MANU"
            self.navigator.cancel(stop_rover=False)
            stop_reply = self.controller.emergency_stop()
            with self._mode_lock:
                self._nav_mode = "MANU"
            return f"Modo MANU activado (control manual por defecto). {stop_reply}"

        if verb == "AUTO":
            if len(args) == 0:
                self.navigator.cancel(stop_rover=False)
                self.controller.emergency_stop()
                with self._mode_lock:
                    self._nav_mode = "AUTO"
                pose = self.get_camera_pose()
                cam_info = (
                    f"Cámara conectada (ArUco={'DETECTADO' if pose['detected'] else 'buscando'})."
                    if pose["connected"]
                    else f"Esperando CamaraBueno.py en TCP:{self.camera_port}."
                )
                return (
                    f"Modo AUTO activado. {cam_info} "
                    f"Envía META <x1> <y1> [x2 y2] [x3 y3] o AUTO <x1> <y1> [x2 y2] [x3 y3] (en metros, máx {MAX_AUTO_WAYPOINTS} waypoints)."
                )

            waypoints = self._parse_waypoints_args(args)
            if waypoints is None:
                return f"[ERROR] Sintaxis invalida. Usa: AUTO o AUTO <x1> <y1> [x2 y2] [x3 y3] (max {MAX_AUTO_WAYPOINTS} waypoints)"
            with self._mode_lock:
                self._nav_mode = "AUTO"
            return self.navigator.start_mission_waypoints(waypoints)

        if verb == "META":
            waypoints = self._parse_waypoints_args(args)
            if waypoints is None:
                return f"[ERROR] Sintaxis invalida. Usa: META <x1> <y1> [x2 y2] [x3 y3] (max {MAX_AUTO_WAYPOINTS} waypoints)"
            if self.nav_mode != "AUTO":
                return "[AVISO] Debes activar primero el modo AUTO (usa: AUTO o AUTO <x> <y>)."
            return self.navigator.start_mission_waypoints(waypoints)

        if self.controller.is_emergency_stop(cmd):
            self.navigator.cancel(stop_rover=False)
            with self._mode_lock:
                self._nav_mode = "MANU"
            return None

        if self.nav_mode == "AUTO" and verb in _MANUAL_DRIVE_VERBS:
            return "[AVISO] Modo AUTO activo: comandos manuales de ruedas bloqueados. Usa MANU o ALTO."

        return None

    def _command_dispatcher_worker(self):
        """Hilo 2: ejecuta comandos de modo/control y devuelve respuestas por UDP al Cliente 1."""
        print(f"[{threading.current_thread().name}] Listo para despachar a control.py...")
        while not self._stop.is_set():
            try:
                cmd, addr = self._q.get(timeout=0.2)
            except queue.Empty:
                continue

            try:
                if cmd.upper() == "PING":
                    pose = self.get_camera_pose()
                    cam_str = "Cámara ON" if pose["connected"] else "Cámara OFF"
                    vision_str = (
                        f" | Visión={self.vision_manager.state.value}"
                        if self.vision_manager is not None
                        else ""
                    )
                    reply = f"Conectado al Rover (Raspberry Pi 5 lista | Modo={self.nav_mode} | {cam_str}{vision_str})"
                elif self.vision_manager is not None and self.vision_manager.accepts_command(cmd):
                    op = cmd.strip().split()[0].upper()
                    if op == "CANCELAR":
                        self.navigator.cancel(stop_rover=False)
                        with self._mode_lock:
                            self._nav_mode = "MANU"
                        reply = self.vision_manager.handle_command(cmd, addr)
                    elif op in ("AJUSTAR", "CAPTURAR") and self.nav_mode == "AUTO":
                        reply = "[VISION][ERROR] Modo AUTO activo: cambia a MANU antes de usar AJUSTAR/CAPTURAR"
                    else:
                        reply = self.vision_manager.handle_command(cmd, addr)
                else:
                    mode_reply = self._handle_navigation_mode_command(cmd)
                    if mode_reply is not None:
                        reply = mode_reply
                    else:
                        reply = self.controller.execute_command(cmd, defer_events=True)
                        verb_tok = cmd.replace(",", " ").strip().split()
                        if (
                            verb_tok
                            and verb_tok[0].replace("_", "-").upper()
                            in ("ESTADO", "STATUS", "LEER", "READ")
                            and self.vision_manager is not None
                            and reply.startswith("Estado Rover ->")
                        ):
                            reply = f"{reply} | {self.vision_manager.get_live_detection_summary()}"

                self._send_udp(reply, addr)
                print(f"[TX->UDP] '{reply}' -> {addr[0]}:{addr[1]}")
            except Exception as e:
                err_msg = f"[ERROR] {e}"
                print(f"[DISPATCH ERR] {e}")
                self._send_udp(err_msg, addr)
            finally:
                # Guarantee chronological delivery of any [EVENT] that followed [ACK]
                self.controller.flush_deferred_events()
                self._q.task_done()
        print(f"[{threading.current_thread().name}] Detenido.")

    def _push_async_event(self, message: str):
        """Called by RoverController when an async hardware event (Gyro turn done / Obstacle) occurs."""
        with self._addr_lock:
            target = self._last_client_addr
        if target is not None:
            self._send_udp(message, target)
            print(f"[EVENT->UDP] '{message}' -> {target[0]}:{target[1]}")

    def _send_udp(self, text: str, addr: tuple[str, int]):
        """Envía de forma thread-safe un datagrama UDP de respuesta hacia `addr`."""
        with self._tx_lock:
            try:
                self._sock.sendto(text.encode("utf-8"), addr)
            except OSError as e:
                if not self._stop.is_set():
                    print(f"[UDP TX ERR] {e}")

    # ── Lifecycle ────────────────────────────────────────────────────────────
    def start(self):
        """Inicia los hilos WiFiListener, CommandDispatcher y CameraTCPListener."""
        self._t1.start()
        self._t2.start()
        self._t3.start()
        print("[SERVER] Hilos WiFiListener, CommandDispatcher y CameraTCPListener activos.")

    def shutdown(self):
        """Cancela navegación autónoma, detiene los 3 hilos de red y cierra los sockets."""
        print("\n[SERVER] Cerrando servidor UDP/TCP...")
        if self.vision_manager is not None:
            self.vision_manager.shutdown()
        self.navigator.cancel(stop_rover=False)
        self._stop.set()
        self._t1.join(timeout=1.0)
        self._t2.join(timeout=1.0)
        self._t3.join(timeout=1.0)
        for s in (self._sock, self._cam_sock):
            try:
                s.close()
            except Exception:
                pass
        print("[SERVER] Servidor UDP/TCP cerrado.")


if __name__ == "__main__":
    # Si se ejecuta server.py directamente, delega a main.py
    from main import main
    main()
