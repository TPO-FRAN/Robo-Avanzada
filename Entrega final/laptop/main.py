"""HMI única para Robo-Avanzada: 2 cámaras (UGREEN fija + móvil brazo), luz de detección y doble terminal UDP.

Usa exactamente el cliente existente (RoverControlClient de client.py) sin
modificar su protocolo. Ninguna cámara se abre directamente en la laptop:
ambos streams llegan por HTTP (/fija.jpg y /movil.jpg) y las muestras se
sincronizan hacia Entrega final/laptop/muestras/.

Instalar: python -m pip install pillow
Iniciar:  python main.py --ip 172.32.227.240
"""
from __future__ import annotations

import argparse
import http.client
import io
import json
import queue
import re
import threading
from datetime import datetime
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener
import tkinter as tk

try:
    from PIL import Image, ImageTk
except ImportError as exc:
    raise SystemExit("Falta Pillow. Instala con: python -m pip install pillow") from exc

from client import RoverControlClient, SERVER_IP, SERVER_PORT
from sample_sync import LaptopSampleSync, MUESTRAS_DIR

BG = "#0B1220"
CARD = "#152238"
FRAME = "#0D192A"
FG = "#EAF1FD"
MUTED = "#A7BAD1"
TEAL = "#20C997"
BLUE = "#377CE5"
RED = "#E04F5F"
AMBER = "#F1C57B"


class HMIControlClient(RoverControlClient):
    """Reutiliza el UDP y receptor asíncrono del cliente real, sin 2ª consola."""

    def __init__(self, server_ip: str, server_port: int, on_response):
        self.on_response = on_response
        super().__init__(server_ip=server_ip, server_port=server_port,
                         spawn_monitor=False, sync_samples=False)

    def _deliver_to_monitor(self, msg: str):
        # El hilo de red NUNCA toca widgets de Tkinter.
        self.on_response(msg)


class SnapshotWorker:
    """Consulta /fija.jpg o /movil.jpg en un hilo; conserva solo el frame nuevo."""

    def __init__(self, url: str):
        self.url = url
        self.frames = queue.Queue(maxsize=1)
        self.statuses = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="HMI-Camera", daemon=True)

    @staticmethod
    def _latest(q, value):
        try:
            q.put_nowait(value)
        except queue.Full:
            try:
                q.get_nowait()
            except queue.Empty:
                pass
            try:
                q.put_nowait(value)
            except queue.Full:
                pass

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()

    def _run(self):
        last_status = None
        opener = build_opener(ProxyHandler({}))
        while not self.stop_event.is_set():
            try:
                req = Request(self.url, headers={"Cache-Control": "no-cache"})
                with opener.open(req, timeout=1.5) as response:
                    raw = response.read(2_000_000)
                image = Image.open(io.BytesIO(raw))
                image.load()
                image = image.convert("RGB")
                self._latest(self.frames, image)
                status = "RECIBIENDO VIDEO"
                delay = 0.12  # ~8 FPS, menos tráfico sobre la red WiFi del rover
            except HTTPError as exc:
                status = "SIN VIDEO: esperando cámara" if exc.code == 503 else f"HTTP {exc.code}"
                delay = 0.5
            except (URLError, TimeoutError, ConnectionError, OSError, http.client.HTTPException):
                status = "SIN CONEXIÓN: revisa Raspberry/puerto 8080"
                delay = 0.8
            except Exception:
                status = "IMAGEN INVÁLIDA: se esperaba JPEG"
                delay = 0.8
            if status != last_status:
                self._latest(self.statuses, status)
                last_status = status
            self.stop_event.wait(delay)


class StatusPoller:
    """Consulta periódicamente /estado para mostrar telemetría de visión en la HMI."""

    def __init__(self, url: str):
        self.url = url
        self.statuses = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="HMI-Status", daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()

    def _run(self):
        opener = build_opener(ProxyHandler({}))
        while not self.stop_event.is_set():
            payload = None
            try:
                req = Request(self.url, headers={"Cache-Control": "no-cache"})
                with opener.open(req, timeout=1.5) as response:
                    payload = json.loads(response.read(65536).decode("utf-8"))
            except Exception:
                payload = None
            SnapshotWorker._latest(self.statuses, payload)
            self.stop_event.wait(0.5)


class RoverHMI:
    def __init__(self, root: tk.Tk, *, server_ip: str, udp_port: int,
                 camera_host: str, http_port: int):
        self.root = root
        self.root.title("Robo-Avanzada | HMI · Ambas cámaras, flag de visión y terminales UDP")
        self.root.configure(bg=BG)
        self.root.geometry("1350x880")
        self.root.minsize(980, 760)
        self.closing = False
        self.nav_mode = "MANU"
        self.history = []
        self.history_index = 0
        self.messages = queue.Queue(maxsize=250)
        self.photos = {}
        self.last_images = {}
        self.image_sizes = {}
        self.labels = {}
        self.camera_status = {}
        self.worker_statuses = {"fija": "Conectando...", "movil": "Conectando..."}
        self.http_camera_errors = {"fija": "", "movil": ""}
        self._http_connected = False
        self._http_had_disconnect = False
        self._last_seen_capture_id = ""
        self.workers = {}
        self.vision_info_label = None
        self.detect_flag_label = None

        self._build_ui(server_ip, udp_port)

        self.client = HMIControlClient(server_ip, udp_port, self._receive_message)
        # URL HMI distinta de UDP: el servidor HTTP está en la Raspberry.
        host = camera_host or server_ip
        self.workers = {
            "fija": SnapshotWorker(f"http://{host}:{http_port}/fija.jpg"),
            "movil": SnapshotWorker(f"http://{host}:{http_port}/movil.jpg"),
        }
        for worker in self.workers.values():
            worker.start()

        self.status_poller = StatusPoller(f"http://{host}:{http_port}/estado")
        self.status_poller.start()

        self.sample_sync = LaptopSampleSync(
            host,
            http_port,
            muestras_dir=MUESTRAS_DIR,
            on_saved=self._on_local_sample_saved,
        )
        self.sample_sync.start()

        threading.Thread(target=self._start_client, name="HMI-UDP", daemon=True).start()
        self.root.after(70, self._refresh)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind_all("<Escape>", self._emergency_shortcut)
        self._write_command_log("HMI iniciada. Ambas cámaras (UGREEN + brazo) y terminales activas.", "info")
        self._write_command_log("Usa MANU para control manual; AUTO X Y para una meta en metros.", "info")
        self._write_command_log(
            f"Visión Hu v2: AJUSTAR centra el brazo | CAPTURAR guarda imagen+CSV en {MUESTRAS_DIR / 'muestras.csv'}.",
            "info",
        )
        self.command_entry.focus_set()

    def _build_ui(self, ip, udp_port):
        header = tk.Frame(self.root, bg=BG, padx=20, pady=12)
        header.pack(fill="x")
        tk.Label(header, text="ROBO-AVANZADA", bg=BG, fg=FG,
                 font=("Segoe UI", 21, "bold")).pack(side="left")
        tk.Label(header, text=f"  ●  Raspberry {ip}  |  UDP {udp_port}",
                 bg=BG, fg=MUTED, font=("Segoe UI", 11)).pack(side="left", padx=12)
        self.mode_label = tk.Label(header, text="MODO MANU", bg=CARD, fg=TEAL,
                                   font=("Segoe UI", 11, "bold"), padx=12, pady=6)
        self.mode_label.pack(side="right")
        self.vision_badge = tk.Label(header, text="VISIÓN: INACTIVO", bg=CARD, fg=MUTED,
                                     font=("Segoe UI", 10, "bold"), padx=12, pady=6)
        self.vision_badge.pack(side="right", padx=(0, 8))

        self.detect_flag_frame = tk.Frame(
            header,
            bg=CARD,
            padx=10,
            pady=5,
            highlightthickness=1,
            highlightbackground="#5A6B82",
        )
        self.detect_flag_frame.pack(side="right", padx=(0, 8))
        self.detect_led_canvas = tk.Canvas(
            self.detect_flag_frame,
            width=14,
            height=14,
            bg=CARD,
            highlightthickness=0,
        )
        self.detect_led_canvas.pack(side="left", padx=(0, 6))
        self.detect_dot_id = self.detect_led_canvas.create_oval(
            2, 2, 12, 12, fill="#5A6B82", outline=""
        )
        self.detect_flag_label = tk.Label(
            self.detect_flag_frame,
            text="SIN FIGURA DETECTADA",
            bg=CARD,
            fg=MUTED,
            font=("Segoe UI", 10, "bold"),
        )
        self.detect_flag_label.pack(side="left")

        # Fila superior: Ambas cámaras (Arriba-Izq: UGREEN fija, Arriba-Der: Móvil brazo)
        top_area = tk.Frame(self.root, bg=BG, padx=18, pady=10)
        top_area.pack(fill="both", expand=True)
        top_area.grid_columnconfigure(0, weight=1, uniform="top_panels")
        top_area.grid_columnconfigure(1, weight=1, uniform="top_panels")
        top_area.grid_rowconfigure(0, weight=1)

        for col, (key, title, subtitle) in enumerate((
            ("fija", "CÁMARA FIJA · UGREEN", "Vista de navegación manual · Cámara USB"),
            ("movil", "CÁMARA MÓVIL · BRAZO / VISIÓN", "Brazo 2 GDL · Hu + Geometría (v2)"),
        )):
            cam_panel = tk.Frame(top_area, bg=CARD, padx=10, pady=10)
            cam_panel.grid(row=0, column=col, sticky="nsew", padx=(0, 8) if col == 0 else (8, 0))
            cam_panel.pack_propagate(False)
            tk.Label(cam_panel, text=title, bg=CARD, fg=FG,
                     font=("Segoe UI", 13, "bold")).pack(anchor="w", padx=4)
            tk.Label(cam_panel, text=subtitle, bg=CARD, fg=MUTED,
                     font=("Segoe UI", 9)).pack(anchor="w", padx=4, pady=(0, 7))
            canvas = tk.Label(cam_panel, text="ESPERANDO VIDEO", bg=FRAME, fg=MUTED,
                              font=("Segoe UI", 13))
            canvas.pack(fill="both", expand=True)
            canvas.bind("<Configure>", lambda e, k=key: self._render(k))
            self.labels[key] = canvas
            cam_status = tk.Label(cam_panel, text="Conectando...", bg=CARD, fg=MUTED,
                                  font=("Segoe UI", 9))
            cam_status.pack(anchor="w", pady=(7, 0), padx=4)
            self.camera_status[key] = cam_status
            if key == "movil":
                self.vision_info_label = tk.Label(
                    cam_panel,
                    text="Visión: esperando /estado HTTP...",
                    bg=CARD,
                    fg=MUTED,
                    font=("Segoe UI", 9),
                )
                self.vision_info_label.pack(anchor="w", pady=(2, 0), padx=4)

        # Fila inferior: Doble terminal estilo client.py (Abajo-Izq: Comandos, Abajo-Der: Respuestas)
        bottom_area = tk.Frame(self.root, bg=BG, padx=18)
        bottom_area.pack(fill="both", expand=False, pady=(0, 14))
        bottom_area.grid_columnconfigure(0, weight=1, uniform="bottom_panels")
        bottom_area.grid_columnconfigure(1, weight=1, uniform="bottom_panels")
        bottom_area.grid_rowconfigure(0, weight=1)

        # Abajo-Izquierda: Terminal de Comandos (cliente laptop)
        terminal = tk.Frame(bottom_area, bg=CARD, padx=12, pady=9)
        terminal.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        tk.Label(terminal, text="TERMINAL DE COMANDOS · CLIENTE LAPTOP",
                 bg=CARD, fg=FG, font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))
        text_area = tk.Frame(terminal, bg=FRAME)
        text_area.pack(fill="both", expand=True)
        self.command_output = tk.Text(text_area, height=6, bg=FRAME, fg=FG,
                                      insertbackground=FG, font=("Consolas", 10),
                                      relief="flat", padx=10, pady=8, wrap="word", state="disabled")
        self.output = self.command_output
        scroll = tk.Scrollbar(text_area, command=self.command_output.yview)
        self.command_output.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.command_output.pack(side="left", fill="both", expand=True)
        self.command_output.tag_configure("tx", foreground="#74D6F7")
        self.command_output.tag_configure("rx", foreground="#A8F0C5")
        self.command_output.tag_configure("vision", foreground="#63E6BE")
        self.command_output.tag_configure("warn", foreground=AMBER)
        self.command_output.tag_configure("info", foreground=MUTED)
        self.command_output.tag_configure("err", foreground="#FF8792")

        entry_row = tk.Frame(terminal, bg=CARD)
        entry_row.pack(fill="x", pady=(8, 2))
        tk.Label(entry_row, text="ROVER >", bg=CARD, fg=TEAL,
                 font=("Consolas", 11, "bold")).pack(side="left", padx=(3, 8))
        self.command_entry = tk.Entry(entry_row, bg=FRAME, fg=FG, insertbackground=FG,
                                      font=("Consolas", 11), relief="flat")
        self.command_entry.pack(side="left", fill="x", expand=True, ipady=7)
        self.command_entry.bind("<Return>", self._submit)
        self.command_entry.bind("<Up>", self._history_up)
        self.command_entry.bind("<Down>", self._history_down)
        self._button(entry_row, "ENVIAR ↵", self._submit, BLUE).pack(side="left", padx=(8, 0))

        # Abajo-Derecha: Terminal de Respuestas (monitor de client.py)
        resp_panel = tk.Frame(bottom_area, bg=CARD, padx=12, pady=9)
        resp_panel.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        tk.Label(resp_panel, text="TERMINAL DE RESPUESTAS · RASPBERRY PI 5",
                 bg=CARD, fg=FG, font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))
        resp_area = tk.Frame(resp_panel, bg=FRAME)
        resp_area.pack(fill="both", expand=True)
        self.response_output = tk.Text(
            resp_area, height=8, bg=FRAME, fg=FG, insertbackground=FG, font=("Consolas", 10),
            relief="flat", padx=10, pady=8, wrap="word", state="disabled",
        )
        resp_scroll = tk.Scrollbar(resp_area, command=self.response_output.yview)
        self.response_output.configure(yscrollcommand=resp_scroll.set)
        resp_scroll.pack(side="right", fill="y")
        self.response_output.pack(side="left", fill="both", expand=True)
        self.response_output.tag_configure("header", foreground=TEAL)
        self.response_output.tag_configure("rx", foreground="#A8F0C5")
        self.response_output.tag_configure("vision", foreground="#63E6BE")
        self.response_output.tag_configure("warn", foreground=AMBER)
        self.response_output.tag_configure("info", foreground=MUTED)
        self.response_output.tag_configure("err", foreground="#FF8792")
        for line in (
            "=" * 58,
            "  TERMINAL DE RESPUESTAS DEL ROVER — RASPBERRY PI 5",
            "  Esperando respuestas y eventos del Rover...",
            "=" * 58,
        ):
            self._append_text_widget(self.response_output, line, "header")

    @staticmethod
    def _button(parent, text, command, bg, padx=10):
        return tk.Button(parent, text=text, command=command, bg=bg, fg="white",
                         activebackground=bg, activeforeground="white", borderwidth=0,
                         font=("Segoe UI", 10, "bold"), padx=padx, pady=7, cursor="hand2")

    def _start_client(self):
        try:
            self.client.start()  # Incluye PING inicial y receptor asíncrono.
        except Exception as exc:
            self._receive_message(f"[ERROR CLIENTE] {exc}")

    def _on_local_sample_saved(self, img_path, row: dict):
        # Hilo de LaptopSampleSync: solo encolar hacia _refresh(), nunca tocar widgets Tk aquí.
        self._receive_message(
            f"[MUESTRA LOCAL] Guardada en muestras/: {img_path.name} + muestras.csv "
            f"(Temp={row.get('temperatura_c', '')}°C, LDR={row.get('ldr_pct', '')}%)"
        )

    def _receive_message(self, msg):
        try:
            self.messages.put_nowait((msg, "rx"))
        except queue.Full:
            try:
                self.messages.get_nowait()
                self.messages.put_nowait((msg, "rx"))
            except queue.Empty:
                pass

    @staticmethod
    def _append_text_widget(widget: tk.Text, line: str, tag: str):
        widget.configure(state="normal")
        widget.insert("end", f"{line}\n", tag)
        # Acota memoria si la HMI permanece muchas horas abierta.
        if int(widget.index("end-1c").split(".")[0]) > 1200:
            widget.delete("1.0", "201.0")
        widget.see("end")
        widget.configure(state="disabled")

    def _write_command_log(self, message: str, tag: str = "info"):
        if self.closing and not self.root.winfo_exists():
            return
        stamp = datetime.now().strftime("%H:%M:%S")
        self._append_text_widget(self.command_output, f"[{stamp}] {message}", tag)

    _write_log = _write_command_log

    def _write_response_log(self, message: str, tag: str = "rx"):
        if self.closing and not self.root.winfo_exists():
            return
        stamp = datetime.now().strftime("%H:%M:%S")
        self._append_text_widget(self.response_output, f"[{stamp}] ➔  {message}", tag)

    def _submit(self, event=None):
        text = self.command_entry.get().strip()
        if text:
            self.command_entry.delete(0, "end")
            self.history.append(text)
            self.history = self.history[-100:]
            self.history_index = len(self.history)
            self.send(text)
        return "break"

    def _history_up(self, event=None):
        if self.history:
            self.history_index = max(0, self.history_index - 1)
            self._replace_entry(self.history[self.history_index])
        return "break"

    def _history_down(self, event=None):
        if self.history:
            self.history_index = min(len(self.history), self.history_index + 1)
            self._replace_entry(self.history[self.history_index]
                                if self.history_index < len(self.history) else "")
        return "break"

    def _replace_entry(self, text):
        self.command_entry.delete(0, "end")
        self.command_entry.insert(0, text)

    def send(self, command):
        if self.closing:
            return
        clean = " ".join(command.replace(",", " ").strip().split())
        if not clean:
            return
        verb = clean.split()[0].upper()
        max_len = 256 if verb in ("AUTO", "META") else 63
        if len(clean) > max_len:
            self._write_log(f"Comando mayor de {max_len} caracteres.", "err")
            return
        if verb in ("HELP", "AYUDA", "H", "?"):
            self._help()
            return
        if verb in ("SALIR", "QUIT", "EXIT", "Q"):
            self.close()
            return
        if verb in ("MANU", "AUTO"):
            self.nav_mode = verb
            self.mode_label.configure(text=f"SOLICITADO {verb}")
        elif verb in ("ALTO", "STOP", "PARAR", "DETENER"):
            self.nav_mode = "MANU"
            self.mode_label.configure(text="ALTO SOLICITADO")
        elif verb == "CANCELAR":
            self.nav_mode = "MANU"
            self.mode_label.configure(text="ALTO / CANCELADO")
        self.client.send_command(clean)
        self._write_command_log(f"[TX -> RPi] {clean}", "tx")

    def emergency_stop(self):
        self.send("ALTO")
        self.command_entry.focus_set()

    def _emergency_shortcut(self, event):
        self.emergency_stop()
        return "break"

    def _help(self):
        self._write_command_log(
            "Comandos: MANU | AUTO [X1 Y1 [X2 Y2] [X3 Y3]] | META X1 Y1 [X2 Y2] [X3 Y3] | "
            "ADELANTE 40 | ATRAS 40 | GIRARD 30 | GIRARI 30 | GIROD 90 | GIROI 90 | "
            "BRAZO 90 120 | BRAZOEXT | BRAZOH | ESTADO (IMU, US, Temp, LDR, figura móvil) | ALTO | SALIR",
            "info",
        )
        self._write_command_log(
            "Visión Hu v2 (en cámara móvil del brazo): CAPTURAR (imagen+CSV en laptop/muestras/) | "
            "AJUSTAR (mueve servos) | PLANTILLA <1-4> | RECARGAR_PLANTILLAS | CANCELAR | VISION_ESTADO.",
            "vision",
        )
        self._write_command_log(
            "AUTO sin coordenadas solo activa modo AUTO. "
            "Para navegar hasta 3 waypoints: AUTO 0.4 0.3 0.8 0.6 1.1 0.3.",
            "info",
        )

    def _set_vision_badge(self, text: str, fg: str, capture_ready: bool = False):
        self.vision_badge.configure(text=text, fg=fg)

    def _update_vision_from_message(self, message: str, default_tag: str) -> str:
        if "[VISION][ERROR]" in message:
            self._set_vision_badge("VISIÓN: ERROR", RED, False)
            return "err"
        if "[VISION] LISTO" in message:
            match = re.search(r"figura=([^\s|]+)", message)
            fig = match.group(1) if match else ""
            suffix = f" ({fig})" if fig else ""
            self._set_vision_badge(f"VISIÓN: LISTO{suffix}", TEAL, True)
            return "vision"
        if "[VISION] AJUSTANDO" in message:
            self._set_vision_badge("VISIÓN: AJUSTANDO", "#74D6F7", False)
            return "vision"
        if "[VISION] CAPTURANDO" in message:
            self._set_vision_badge("VISIÓN: CAPTURANDO", AMBER, False)
            return "vision"
        if "[VISION] CAPTURA_GUARDADA" in message:
            self._set_vision_badge("VISIÓN: CAPTURADA", TEAL, False)
            return "vision"
        if "[VISION] CANCELADO" in message:
            self._set_vision_badge("VISIÓN: CANCELADO", AMBER, False)
            return "warn"
        if "[VISION]" in message:
            return "vision"
        return default_tag

    @staticmethod
    def _format_camera_status(worker_status: str, http_error: str) -> tuple[str, str]:
        if worker_status == "RECIBIENDO VIDEO":
            return ("RECIBIENDO VIDEO", TEAL)
        detail = (http_error or "").strip()
        if worker_status.startswith("SIN VIDEO") and detail:
            return (f"SIN VIDEO (503): {detail}", AMBER)
        return (worker_status, AMBER)

    def _update_camera_status_label(self, key: str):
        label = self.camera_status.get(key)
        if label is None:
            return
        text, color = self._format_camera_status(
            self.worker_statuses.get(key, "Conectando..."),
            self.http_camera_errors.get(key, ""),
        )
        label.configure(text=text, fg=color)

    @staticmethod
    def _format_detection_flag(payload: dict | None) -> tuple[str, str, str, str]:
        """Devuelve (texto, led_color, bg_color, fg_color) para la luz de detección."""
        if not isinstance(payload, dict):
            return ("DETECCIÓN: SIN CONEXIÓN", RED, CARD, MUTED)
        v = payload.get("vision")
        if not isinstance(v, dict) or not v.get("habilitada"):
            return ("DETECCIÓN: INACTIVA", "#5A6B82", CARD, MUTED)
        if v.get("detectado"):
            figura = str(v.get("figura_actual") or "").strip()
            confirmado = bool(v.get("confirmado")) or (
                figura not in ("", "?", "Sin identificar", "SIN_MARCADOR")
            )
            if confirmado and figura:
                suffix = " [CENTRADA]" if v.get("centrado") else ""
                return (f"FIGURA: {figura}{suffix}", TEAL, "#123B32", "#A8F0C5")
            return ("OBJETO NARANJA (CLASIFICANDO...)", AMBER, "#3A2E14", AMBER)
        return ("SIN FIGURA DETECTADA", "#5A6B82", CARD, MUTED)

    def _update_detection_flag(self, payload: dict | None):
        if getattr(self, "detect_flag_label", None) is None:
            return
        text, led_color, bg_color, fg_color = self._format_detection_flag(payload)
        self.detect_flag_frame.configure(bg=bg_color, highlightbackground=led_color)
        self.detect_led_canvas.configure(bg=bg_color)
        self.detect_led_canvas.itemconfigure(self.detect_dot_id, fill=led_color)
        self.detect_flag_label.configure(text=text, bg=bg_color, fg=fg_color)

    def _apply_http_status(self, payload: dict | None):
        if not isinstance(payload, dict):
            if self._http_connected:
                self._http_had_disconnect = True
            self._http_connected = False
            self.http_camera_errors["fija"] = ""
            self.http_camera_errors["movil"] = ""
            self._update_camera_status_label("fija")
            self._update_camera_status_label("movil")
            self._update_detection_flag(None)
            if self.vision_info_label is not None:
                self.vision_info_label.configure(
                    text="Visión: sin conexión con /estado HTTP",
                    fg=AMBER,
                )
            return

        if not self._http_connected:
            self._http_connected = True
            if self._http_had_disconnect or not self.client._got_first_reply.is_set():
                self._http_had_disconnect = False
                try:
                    self.client.send_command("PING")
                except Exception:
                    pass

        self.http_camera_errors["fija"] = str(payload.get("fija_error") or "")
        self.http_camera_errors["movil"] = str(payload.get("movil_error") or "")
        self._update_camera_status_label("fija")
        self._update_camera_status_label("movil")
        self._update_detection_flag(payload)

        if self.vision_info_label is None:
            return

        v = payload.get("vision")
        if not isinstance(v, dict) or not v.get("habilitada"):
            err = self.http_camera_errors["movil"].strip() or "Visión no configurada"
            self.vision_info_label.configure(text=f"Visión: {err}", fg=MUTED)
            return

        plantillas = v.get("plantillas", 0)
        ajuste = "AUTO" if v.get("ajuste_habilitado") else "MANUAL"
        estado = v.get("estado", "INACTIVO")
        if v.get("detectado"):
            score_val = v.get("score")
            score_txt = f" | score={score_val:.2f}" if isinstance(score_val, (int, float)) else ""
            det = f"{v.get('figura_actual', '?')} ({float(v.get('area_px2', 0.0)):.0f} px²{score_txt})"
            if v.get("centrado"):
                det += " [CENTRADO]"
        else:
            det = "Sin marcador"
        captura = v.get("ultima_captura")
        captura_id = str(v.get("ultima_captura_id") or "")
        if captura_id and captura_id != self._last_seen_capture_id:
            self._last_seen_capture_id = captura_id
            self.sample_sync.trigger_sync()
        parts = [f"Plantillas: {plantillas}", f"Ajuste: {ajuste}", f"Detección: {det}"]
        if captura:
            parts.append(f"Última: {captura}")
        if v.get("ultimo_error"):
            parts.append(f"Aviso: {v['ultimo_error']}")
        self.vision_info_label.configure(
            text=" | ".join(parts),
            fg=TEAL if v.get("centrado") else MUTED,
        )

        if estado == "LISTO":
            self._set_vision_badge("VISIÓN: LISTO", TEAL, True)
        elif estado == "AJUSTANDO":
            self._set_vision_badge("VISIÓN: AJUSTANDO", "#74D6F7", False)
        elif estado == "CAPTURANDO":
            self._set_vision_badge("VISIÓN: CAPTURANDO", AMBER, False)
        elif estado == "ERROR":
            self._set_vision_badge("VISIÓN: ERROR", RED, False)
        elif estado == "CANCELADO":
            self._set_vision_badge("VISIÓN: CANCELADO", AMBER, False)
        elif estado == "CAPTURA_GUARDADA":
            self._set_vision_badge("VISIÓN: CAPTURADA", TEAL, False)
        elif estado == "INACTIVO":
            self._set_vision_badge("VISIÓN: INACTIVO", MUTED, False)

    def _render(self, key):
        if key not in self.last_images or key not in self.labels or self.closing:
            return
        label = self.labels[key]
        width = max(100, label.winfo_width() - 10)
        height = max(100, label.winfo_height() - 10)
        if self.image_sizes.get(key) == (width, height) and key in self.photos:
            return
        image = self.last_images[key]
        scale = min(width / image.width, height / image.height)
        size = (max(1, int(image.width * scale)), max(1, int(image.height * scale)))
        thumb = image.resize(size, Image.Resampling.LANCZOS)
        photo = ImageTk.PhotoImage(thumb)
        label.configure(image=photo, text="")
        self.photos[key] = photo
        self.image_sizes[key] = (width, height)

    def _refresh(self):
        if self.closing:
            return
        # Extrae paquetes UDP fuera de los hilos de widgets de Tkinter.
        for _ in range(35):
            try:
                message, tag = self.messages.get_nowait()
            except queue.Empty:
                break
            if "Modo AUTO activado" in message:
                self.mode_label.configure(text="MODO AUTO")
            elif "Modo MANU" in message or "Modo manual" in message:
                self.mode_label.configure(text="MODO MANU")
            tag = self._update_vision_from_message(message, tag)
            if "[VISION] CAPTURA_GUARDADA" in message:
                self.sample_sync.trigger_sync()
            self._write_response_log(message, tag)

        latest_http = None
        has_http = False
        try:
            while True:
                latest_http = self.status_poller.statuses.get_nowait()
                has_http = True
        except queue.Empty:
            pass
        if has_http:
            self._apply_http_status(latest_http)

        for key, worker in self.workers.items():
            try:
                while True:
                    status = worker.statuses.get_nowait()
                    self.worker_statuses[key] = status
                    self._update_camera_status_label(key)
                    if status != "RECIBIENDO VIDEO":
                        # No dejar congelado un fotograma viejo como si fuera imagen en vivo.
                        self.last_images.pop(key, None)
                        self.photos.pop(key, None)
                        self.image_sizes.pop(key, None)
                        self.labels[key].configure(image="", text="SIN VIDEO")
            except queue.Empty:
                pass
            latest_image = None
            try:
                while True:
                    latest_image = worker.frames.get_nowait()
            except queue.Empty:
                pass
            if latest_image is not None:
                self.last_images[key] = latest_image
                self.image_sizes.pop(key, None)
                self._render(key)
        self.root.after(80, self._refresh)

    def close(self):
        if self.closing:
            return
        self._write_log("Cerrando HMI: enviando ALTO de seguridad...", "err")
        self.closing = True
        self.sample_sync.stop()
        self.status_poller.stop()
        for worker in self.workers.values():
            worker.stop()
        try:
            # UDP no garantiza entrega: tres envíos breves. También se requiere
            # paro físico para pruebas reales con personas cerca.
            for _ in range(3):
                self.client.send_command("ALTO")
            self.client.close()
        finally:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="HMI con cámara fija, visión del brazo en Pi y doble terminal UDP")
    parser.add_argument("--ip", default=SERVER_IP, help="IP de Raspberry para UDP")
    parser.add_argument("--port", type=int, default=SERVER_PORT, help="Puerto UDP original (2222)")
    parser.add_argument("--camera-host", default=None,
                        help="IP del servidor de imágenes (por defecto --ip)")
    parser.add_argument("--http-port", type=int, default=8080)
    args = parser.parse_args()
    root = tk.Tk()
    RoverHMI(root, server_ip=args.ip, udp_port=args.port,
             camera_host=args.camera_host or args.ip, http_port=args.http_port)
    root.mainloop()


if __name__ == "__main__":
    main()
