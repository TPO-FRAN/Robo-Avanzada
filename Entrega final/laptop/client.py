"""
laptop/client.py — Cliente UDP de Doble Terminal para Control del Rover (Entrega Final).

Arquitectura y Modos de Navegación:
  - Terminal 1 (Command CLI)      : Envía comandos hacia la Raspberry Pi 5 por UDP:2222 y permite
                                    alternar entre modo `MANU` (por defecto, comandos cotidianos como
                                    ADELANTE, ATRAS, GIRARD, BRAZO, etc.) y modo `AUTO` (navegación
                                    autónoma con cámara aérea ArUco + planificador A* indicando meta en metros).
  - Terminal 2 (Response Monitor) : Se abre automáticamente en otra consola (`--monitor`) usando
                                    puerto local efímero sin conflictos y handshake `__MONITOR_READY__`.
"""
import argparse
import math
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

SERVER_IP    = "172.32.227.240"
SERVER_PORT  = 2222
HTTP_PORT    = 8080
MONITOR_PORT = 0  # 0 = conflict-free OS-assigned ephemeral UDP port
BUF_SIZE     = 2048
MAX_AUTO_WAYPOINTS = 3

try:
    from sample_sync import LaptopSampleSync
except Exception:  # pragma: no cover - respaldo si se importa client.py fuera de laptop/
    LaptopSampleSync = None


def _disable_windows_udp_connreset(sock: socket.socket):
    """Prevents Windows Winsock ICMP Port-Unreachable (WinError 10054) from dropping UDP reads."""
    if os.name == "nt" and hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass


class MonitorTerminalLauncher:
    """
    Launches a second terminal window running `client.py --monitor` so that
    Raspberry Pi responses and asynchronous sensor/IMU events are displayed
    in a dedicated terminal window without port collisions.
    """
    @staticmethod
    def launch(monitor_port: int = 0, ack_port: int = 0) -> subprocess.Popen | None:
        script_path = str(Path(__file__).resolve())
        cmd = [
            sys.executable,
            script_path,
            "--monitor",
            "--monitor-port", str(monitor_port),
            "--ack-port",     str(ack_port),
        ]

        try:
            if os.name == "nt":
                return subprocess.Popen(
                    cmd,
                    creationflags=subprocess.CREATE_NEW_CONSOLE,
                )

            if sys.platform == "darwin":
                escaped = " ".join(f'\\"{arg}\\"' for arg in cmd)
                osa = f'tell application "Terminal" to do script "{escaped}"'
                return subprocess.Popen(["osascript", "-e", osa])

            for term in ("gnome-terminal", "konsole", "xfce4-terminal", "x-terminal-emulator", "xterm"):
                if shutil.which(term):
                    if term == "gnome-terminal":
                        return subprocess.Popen([term, "--"] + cmd)
                    return subprocess.Popen([term, "-e"] + cmd)
        except Exception as e:
            print(f"[WARN] No se pudo abrir la segunda terminal automáticamente ({e}).")

        return None


class ResponseMonitorTerminal:
    """
    Runs inside the second terminal window opened by MonitorTerminalLauncher.
    Binds an exclusive localhost UDP port (no SO_REUSEADDR port hijacking on Windows),
    reports its actual bound port back to Terminal 1 via `__MONITOR_READY__|<port>`,
    and displays every response and asynchronous event from the Raspberry Pi 5.
    """
    def __init__(self, port: int = 0, ack_port: int = 0):
        self.ack_port = ack_port
        self._sock    = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _disable_windows_udp_connreset(self._sock)
        self._sock.bind(("127.0.0.1", port))
        self.port = self._sock.getsockname()[1]
        self._sock.settimeout(0.5)

    def run(self):
        if hasattr(sys.stdout, "reconfigure"):
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        if os.name == "nt":
            os.system("chcp 65001 >nul & title Terminal de Respuestas del Rover (Raspberry Pi 5)")

        # Send deterministic handshake with actual bound port back to Terminal 1
        if self.ack_port > 0:
            handshake = f"__MONITOR_READY__|{self.port}".encode("utf-8")
            try:
                self._sock.sendto(handshake, ("127.0.0.1", self.ack_port))
            except OSError:
                pass

        print("=" * 72)
        print("  TERMINAL DE RESPUESTAS DEL ROVER — RASPBERRY PI 5 (Entrega Final)")
        print(f"  Canal local IPC activo en 127.0.0.1:{self.port}")
        print("=" * 72)
        print("  Esperando respuestas y eventos del Rover...\n")

        try:
            while True:
                try:
                    data, _ = self._sock.recvfrom(BUF_SIZE)
                    msg = data.decode("utf-8", errors="replace").strip()
                    if not msg:
                        continue
                    if msg == "__CLOSE_MONITOR__":
                        print("\n[INFO] Cliente de comandos cerrado. Saliendo de la terminal de respuestas...")
                        time.sleep(0.8)
                        break

                    ts = datetime.now().strftime("%H:%M:%S")
                    print(f"  [{ts}] ➔  {msg}")
                except (socket.timeout, ConnectionResetError):
                    continue
        except KeyboardInterrupt:
            print("\n[INFO] Monitor finalizado.")
        finally:
            self._sock.close()


class RoverControlClient:
    """
    Object-oriented UDP client for the Laptop Command Terminal.
    Uses two isolated sockets:
      - `self._net_sock` : Communicates exclusively with Raspberry Pi 5 over WiFi/UDP.
      - `self._ipc_sock` : Forwards incoming messages exclusively to Terminal 2 on 127.0.0.1.
    """
    def __init__(
        self,
        server_ip: str = SERVER_IP,
        server_port: int = SERVER_PORT,
        monitor_port: int = MONITOR_PORT,
        spawn_monitor: bool = True,
        http_port: int = HTTP_PORT,
        sync_samples: bool = True,
    ):
        resolved_ip = self._resolve_host(server_ip)
        self._server_addr   = (resolved_ip, server_port)
        self._http_port     = int(http_port)
        self._sync_samples  = bool(sync_samples)
        self._monitor_addr: tuple[str, int] | None = (
            ("127.0.0.1", monitor_port) if monitor_port > 0 else None
        )
        self._req_monitor_port = monitor_port
        self._spawn_monitor    = spawn_monitor

        self._net_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _disable_windows_udp_connreset(self._net_sock)
        self._net_sock.settimeout(0.3)

        self._ipc_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _disable_windows_udp_connreset(self._ipc_sock)
        self._ipc_sock.bind(("127.0.0.1", 0))
        self._ipc_sock.settimeout(0.2)

        self._stop = threading.Event()
        self._got_first_reply = threading.Event()
        self._nav_mode = "MANU"  # Modo por defecto: control manual cotidiano
        self._monitor_proc: subprocess.Popen | None = None
        self._sample_sync = None
        if self._sync_samples and LaptopSampleSync is not None:
            self._sample_sync = LaptopSampleSync(
                resolved_ip,
                self._http_port,
                on_saved=self._on_local_sample_saved,
            )
        self._rx_thread = threading.Thread(
            target=self._udp_receiver_worker,
            daemon=True,
            name="UDPResponseForwarder",
        )

    def _on_local_sample_saved(self, img_path: Path, row: dict):
        self._deliver_to_monitor(
            f"[MUESTRA LOCAL] Guardada en laptop/muestras/: {img_path.name} + muestras.csv "
            f"(Temp={row.get('temperatura_c', '')}°C, LDR={row.get('ldr_pct', '')}%)"
        )

    @staticmethod
    def _resolve_host(host: str) -> str:
        try:
            return socket.gethostbyname(host)
        except socket.gaierror:
            print(f"[WARN] No se pudo resolver '{host}'; se intentará usar literalmente.")
            return host

    def _is_monitor_alive(self) -> bool:
        return (
            self._monitor_proc is not None
            and self._monitor_proc.poll() is None
            and self._monitor_addr is not None
        )

    def _wait_for_monitor_ready(self, timeout: float = 3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._monitor_proc is None or self._monitor_proc.poll() is not None:
                return
            try:
                data, _ = self._ipc_sock.recvfrom(256)
                text = data.decode("utf-8", errors="replace").strip()
                if text.startswith("__MONITOR_READY__|"):
                    bound_port = int(text.split("|", 1)[1])
                    self._monitor_addr = ("127.0.0.1", bound_port)
                    return
            except (socket.timeout, ConnectionResetError, ValueError):
                continue

    def _deliver_to_monitor(self, msg: str):
        if self._is_monitor_alive() and self._monitor_addr is not None:
            try:
                self._ipc_sock.sendto(msg.encode("utf-8"), self._monitor_addr)
                return
            except OSError:
                pass
        ts = datetime.now().strftime("%H:%M:%S")
        print(f"\n  [{ts} RPi] ➔  {msg}")

    def start(self):
        if self._spawn_monitor:
            ack_port = self._ipc_sock.getsockname()[1]
            self._monitor_proc = MonitorTerminalLauncher.launch(
                monitor_port=self._req_monitor_port,
                ack_port=ack_port,
            )
            if self._monitor_proc is not None and self._monitor_proc.poll() is None:
                self._wait_for_monitor_ready(timeout=3.0)

        self._rx_thread.start()
        if self._sample_sync is not None:
            self._sample_sync.start()

        # Register client address with Raspberry Pi server and check initial reachability
        try:
            self._net_sock.sendto(b"PING", self._server_addr)
            if not self._got_first_reply.wait(timeout=0.9):
                self._deliver_to_monitor(
                    f"[AVISO] Sin respuesta inicial de {self._server_addr[0]}:{self._server_addr[1]} "
                    f"(verifica IP o que main.py esté corriendo en la Raspberry Pi)"
                )
        except OSError as e:
            self._deliver_to_monitor(f"[AVISO RED] No se pudo enviar PING inicial: {e}")

    def _udp_receiver_worker(self):
        """
        Continuously receives UDP datagrams from the Raspberry Pi 5 (both synchronous
        command replies and asynchronous IMU/Ultrasonic events) and forwards them to
        the Response Monitor Terminal (with automatic inline fallback if Terminal 2 was closed).
        """
        while not self._stop.is_set():
            try:
                data, addr = self._net_sock.recvfrom(BUF_SIZE)
                if addr[1] != self._server_addr[1]:
                    continue
                msg = data.decode("utf-8", errors="replace").strip()
                if not msg:
                    continue

                self._got_first_reply.set()
                if "[VISION] CAPTURA_GUARDADA" in msg and self._sample_sync is not None:
                    self._sample_sync.trigger_sync()
                self._deliver_to_monitor(msg)
            except (socket.timeout, ConnectionResetError):
                continue
            except OSError:
                if not self._stop.is_set():
                    time.sleep(0.05)

    def send_command(self, cmd: str):
        clean = cmd.strip()
        if not clean:
            return
        verb = clean.replace(",", " ").split()[0].upper()
        max_len = 256 if verb in ("AUTO", "META") else 63
        if len(clean) > max_len:
            print(f"  [ERR] El comando excede el límite de {max_len} caracteres.")
            return
        try:
            self._net_sock.sendto(clean.encode("utf-8"), self._server_addr)
            print(f"  [TX -> RPi] {clean}")
        except OSError as e:
            print(f"  [ERR UDP] No se pudo enviar el comando: {e}")

    def close(self):
        self._stop.set()
        if self._sample_sync is not None:
            self._sample_sync.stop()
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.8)
        if self._is_monitor_alive() and self._monitor_addr is not None:
            try:
                self._ipc_sock.sendto(b"__CLOSE_MONITOR__", self._monitor_addr)
            except OSError:
                pass
        for s in (self._net_sock, self._ipc_sock):
            try:
                s.close()
            except Exception:
                pass

    @staticmethod
    def _print_help():
        print("=" * 74)
        print("  TERMINAL DE COMANDOS DEL ROVER — CLIENTE LAPTOP (Entrega Final)")
        print("-" * 74)
        print("  Comandos de Movilidad (2x L298N Mini en ESP32 DevKit):")
        print("    ADELANTE [0-100]              Ej: ADELANTE 50 (Avance recto a velocidad fija)")
        print("    ATRAS [0-100]                 Ej: ATRAS 40    (Retroceso recto)")
        print("    GIRARD <1-100>                Ej: GIRARD 30   (Giro diferencial der: Izq=+30, Der=-30)")
        print("    GIRARI <1-100>                Ej: GIRARI 30   (Giro diferencial izq: Izq=-30, Der=+30)")
        print("    ALTO                          Detiene ruedas y brazo (alias: STOP, PARAR)")
        print("-" * 74)
        print("  Comandos del Brazo Robótico (2 GDL directo en ESP32 LEDC):")
        print("    BRAZOEXT                      Extiende el brazo suavemente (alias: ARM-EXTEND)")
        print("    BRAZOH                        Regresa el brazo a posición home (alias: ARM-HOME)")
        print("    BRAZO <base 0-180> <codo 0-180> Ej: BRAZO 90 120")
        print("-" * 74)
        print("  Sensores y Giros en Grados (IMU GY-511 LSM303DLHC):")
        print("    GIROD <1-360>                 Ej: GIROD 20    (Giro cerrado 20° a la derecha)")
        print("    GIROI <1-360>                 Ej: GIROI 20    (Giro cerrado 20° a la izquierda)")
        print("    ESTADO                        Consulta IMU, US, Temp, LDR y figura en cámara móvil (alias: STATUS)")
        print("-" * 74)
        print("  Modos de Navegación (Manual por defecto <-> Autónomo A* + ArUco):")
        print("    MANU                          Modo manual por defecto (control con comandos)")
        print("    AUTO                          Activa modo autónomo y solicita hasta 3 waypoints (m)")
        print("    AUTO <x1> <y1> [x2 y2] [x3 y3] Ej: AUTO 0.4 0.3 0.8 0.6 1.1 0.3 (máx 3 waypoints)")
        print("    META <x1> <y1> [x2 y2] [x3 y3] Ej: META 1.50 0.60 (actualiza meta/ruta en AUTO)")
        print("-" * 74)
        print("  Sistema de Visión (Cámara móvil del brazo — Hu v2):")
        print("    CAPTURAR                      Guarda imagen + CSV (Temp/LDR/IMU/US) en laptop/muestras/")
        print("    AJUSTAR                       Centra el marcador naranja en la cámara (opcional)")
        print("    PLANTILLA <1-4>               Guarda plantilla (1:Cuadrado 2:Triangulo 3:Irr1 4:Irr2)")
        print("    RECARGAR_PLANTILLAS           Recarga las plantillas PNG desde disco")
        print("    CANCELAR                      Cancela visión y envía paro ALTO al ESP32")
        print("    VISION_ESTADO                 Consulta estado, figura, plantillas y última captura")
        print("-" * 74)
        print("    AYUDA                         Muestra esta ayuda (alias: HELP, h)")
        print("    SALIR                         Detiene el rover y cierra el cliente (alias: QUIT, q)")
        print("=" * 74)

    @staticmethod
    def _prompt_auto_targets(
        max_waypoints: int = MAX_AUTO_WAYPOINTS,
    ) -> list[tuple[float, float]] | None:
        """
        Solicita al usuario entre 1 y `max_waypoints` coordenadas métricas `(X, Y)` en metros.
        Retorna `[]` si se presiona Enter vacío para solo activar `AUTO`, o `None` si hubo error.
        """
        targets: list[tuple[float, float]] = []
        try:
            for idx in range(1, max_waypoints + 1):
                if idx == 1:
                    prompt_x = "  [AUTO] Waypoint 1 - X en metros (Enter para solo activar AUTO): "
                else:
                    prompt_x = f"  [AUTO] Waypoint {idx} - X en metros (Enter para terminar): "
                raw_x = input(prompt_x).strip()
                if not raw_x:
                    break
                raw_y = input(f"  [AUTO] Waypoint {idx} - Y en metros: ").strip()
                if not raw_y:
                    break
                x_val = float(raw_x)
                y_val = float(raw_y)
                if not (math.isfinite(x_val) and math.isfinite(y_val)):
                    raise ValueError("Coordenada no finita")
                targets.append((x_val, y_val))
        except EOFError:
            return targets
        except ValueError:
            print("  [ERR] Coordenada inválida. Usa números finitos en metros (ej: 1.20).")
            return None
        return targets

    def _process_cli_entry(self, entry: str) -> bool:
        """
        Procesa una línea ingresada por el usuario en Terminal 1, gestionando alternancia
        de modos `MANU`/`AUTO`, consulta de ayuda y salida segura.
        Retorna `False` cuando el usuario solicita cerrar el cliente.
        """
        clean = " ".join(entry.replace(",", " ").strip().split())
        if not clean:
            return True

        low = clean.lower()
        if low in ("q", "quit", "exit", "salir"):
            print("  [INFO] Enviando ALTO de seguridad y cerrando...")
            self._nav_mode = "MANU"
            self.send_command("ALTO")
            time.sleep(0.2)
            return False
        if low in ("help", "h", "?", "ayuda"):
            self._print_help()
            return True

        tokens = clean.split(" ")
        verb = tokens[0].upper()

        if verb == "MANU":
            self._nav_mode = "MANU"
            self.send_command("MANU")
            return True

        if verb == "AUTO":
            self._nav_mode = "AUTO"
            if len(tokens) == 1:
                targets = self._prompt_auto_targets()
                if targets is None:
                    return True
                if targets:
                    coords_str = " ".join(f"{x:.3f} {y:.3f}" for x, y in targets)
                    self.send_command(f"AUTO {coords_str}")
                else:
                    self.send_command("AUTO")
            else:
                self.send_command(clean)
            return True

        if verb in ("ALTO", "STOP", "PARAR", "DETENER", "CANCELAR"):
            self._nav_mode = "MANU"

        self.send_command(entry)
        return True

    def run_cli(self):
        """Ejecuta el bucle interactivo principal de la Terminal 1 (Comandos del Rover)."""
        if hasattr(sys.stdout, "reconfigure"):
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        if os.name == "nt":
            os.system("chcp 65001 >nul & title Terminal de Comandos del Rover (Cliente Laptop)")

        self.start()
        self._print_help()
        print(f"  Conectado hacia Raspberry Pi -> {self._server_addr[0]}:{self._server_addr[1]}")
        if self._server_addr[1] == 2223:
            print("  Modo visión independiente (UDP 2223): usa MANU, BRAZO, CAPTURAR, AJUSTAR, PLANTILLA, CANCELAR.")
        else:
            print("  Modo inicial: MANU (escribe AUTO para navegación autónoma con cámara ArUco)")
            print("  Comandos de visión disponibles: CAPTURAR (directo), AJUSTAR, PLANTILLA <1-4>, CANCELAR, VISION_ESTADO")
        print("  (Las respuestas de la Raspberry Pi se muestran en la 2da terminal)\n")

        try:
            while True:
                entry = input(f"[{self._nav_mode} - ROVER] > ").strip()
                if not entry:
                    continue
                if not self._process_cli_entry(entry):
                    break
        except KeyboardInterrupt:
            print("\n  [INFO] Interrupción detectada. Enviando ALTO...")
            self.send_command("ALTO")
            time.sleep(0.2)
        finally:
            self.close()


def main():
    parser = argparse.ArgumentParser(
        description="Cliente UDP de Doble Terminal para Control de Rover (Entrega Final)"
    )
    parser.add_argument("--ip",           default=SERVER_IP,   help=f"IP de la Raspberry Pi 5 (default: {SERVER_IP})")
    parser.add_argument("--port",         type=int, default=SERVER_PORT,  help=f"Puerto UDP servidor (default: {SERVER_PORT})")
    parser.add_argument("--http-port",    type=int, default=HTTP_PORT,    help=f"Puerto HTTP de capturas en Raspberry (default: {HTTP_PORT})")
    parser.add_argument("--monitor",      action="store_true", help="Ejecuta esta instancia como la Terminal 2 (Monitor de Respuestas)")
    parser.add_argument("--monitor-port", type=int, default=MONITOR_PORT, help="Puerto local del monitor (0 = automático libre)")
    parser.add_argument("--ack-port",     type=int, default=0,            help=argparse.SUPPRESS)
    parser.add_argument("--no-spawn",     action="store_true", help="No abrir automáticamente la segunda ventana de terminal")
    args = parser.parse_args()

    if args.monitor:
        monitor = ResponseMonitorTerminal(port=args.monitor_port, ack_port=args.ack_port)
        monitor.run()
    else:
        client = RoverControlClient(
            server_ip=args.ip,
            server_port=args.port,
            monitor_port=args.monitor_port,
            spawn_monitor=not args.no_spawn,
            http_port=args.http_port,
        )
        client.run_cli()


if __name__ == "__main__":
    main()
