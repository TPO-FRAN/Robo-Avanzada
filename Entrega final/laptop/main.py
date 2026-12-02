"""HMI única para Robo-Avanzada: 2 cámaras + terminal UDP integrada.

Usa exactamente el cliente existente (RoverControlClient de client.py) sin
modificar su protocolo. Ninguna cámara se abre directamente en la laptop.

Instalar: python -m pip install pillow
Iniciar:  python main.py --ip 172.31.57.190
"""
from __future__ import annotations

import argparse
import io
import queue
import threading
from datetime import datetime
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
import tkinter as tk

try:
    from PIL import Image, ImageTk
except ImportError as exc:
    raise SystemExit("Falta Pillow. Instala con: python -m pip install pillow") from exc

from client import RoverControlClient, SERVER_IP, SERVER_PORT

BG = "#0B1220"
CARD = "#152238"
FRAME = "#0D192A"
FG = "#EAF1FD"
MUTED = "#A7BAD1"
TEAL = "#20C997"
BLUE = "#377CE5"
RED = "#E04F5F"


class HMIControlClient(RoverControlClient):
    """Reutiliza el UDP y receptor asíncrono del cliente real, sin 2ª consola."""

    def __init__(self, server_ip: str, server_port: int, on_response):
        self.on_response = on_response
        super().__init__(server_ip=server_ip, server_port=server_port,
                         spawn_monitor=False)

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
        while not self.stop_event.is_set():
            try:
                req = Request(self.url, headers={"Cache-Control": "no-cache"})
                with urlopen(req, timeout=1.5) as response:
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
            except (URLError, TimeoutError, ConnectionError, OSError) as exc:
                status = "SIN CONEXIÓN: revisa Raspberry/puerto 8080"
                delay = 0.8
            except Exception:
                status = "IMAGEN INVÁLIDA: se esperaba JPEG"
                delay = 0.8
            if status != last_status:
                self._latest(self.statuses, status)
                last_status = status
            self.stop_event.wait(delay)


class RoverHMI:
    def __init__(self, root: tk.Tk, *, server_ip: str, udp_port: int,
                 camera_host: str, http_port: int):
        self.root = root
        self.root.title("Robo-Avanzada | HMI de control y cámaras")
        self.root.configure(bg=BG)
        self.root.geometry("1350x860")
        self.root.minsize(960, 740)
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
        self.workers = {}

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

        threading.Thread(target=self._start_client, name="HMI-UDP", daemon=True).start()
        self.root.after(70, self._refresh)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind_all("<Escape>", self._emergency_shortcut)
        self._write_log("HMI iniciada. La terminal usa el cliente UDP original.", "info")
        self._write_log("Usa MANU para control manual; AUTO X Y para una meta en metros.", "info")
        self.command_entry.focus_set()

    def _build_ui(self, ip, udp_port):
        header = tk.Frame(self.root, bg=BG, padx=20, pady=14)
        header.pack(fill="x")
        tk.Label(header, text="ROBO-AVANZADA", bg=BG, fg=FG,
                 font=("Segoe UI", 21, "bold")).pack(side="left")
        tk.Label(header, text=f"  ●  Raspberry {ip}  |  UDP {udp_port}",
                 bg=BG, fg=MUTED, font=("Segoe UI", 11)).pack(side="left", padx=12)
        self.mode_label = tk.Label(header, text="MODO MANU", bg=CARD, fg=TEAL,
                                   font=("Segoe UI", 11, "bold"), padx=12, pady=6)
        self.mode_label.pack(side="right")

        bar = tk.Frame(self.root, bg=CARD, padx=18, pady=11)
        bar.pack(fill="x", padx=18)
        self._button(bar, "MANU", lambda: self.send("MANU"), BLUE).pack(side="left", padx=3)
        self._button(bar, "AUTO", lambda: self.send("AUTO"), BLUE).pack(side="left", padx=3)
        self._button(bar, "ESTADO", lambda: self.send("ESTADO"), "#425F86").pack(side="left", padx=3)
        tk.Label(bar, text="Velocidad %:", bg=CARD, fg=FG,
                 font=("Segoe UI", 10)).pack(side="left", padx=(16, 5))
        self.speed = tk.Spinbox(bar, from_=1, to=100, width=4, justify="center",
                                font=("Segoe UI", 11), bg=FRAME, fg=FG,
                                insertbackground=FG, relief="flat", buttonbackground=FRAME)
        self.speed.delete(0, "end")
        self.speed.insert(0, "40")
        self.speed.pack(side="left")
        for label, verb in (("↑", "ADELANTE"), ("↓", "ATRAS"),
                            ("↶", "GIRARI"), ("↷", "GIRARD")):
            self._button(bar, label, lambda v=verb: self.send(f"{v} {self._speed()}"),
                         "#25496E").pack(side="left", padx=3)
        self._button(bar, "■  ALTO (ESC)", self.emergency_stop, RED,
                     padx=15).pack(side="right")

        camera_area = tk.Frame(self.root, bg=BG, padx=18, pady=14)
        camera_area.pack(fill="both", expand=True)
        camera_area.grid_columnconfigure(0, weight=1, uniform="cams")
        camera_area.grid_columnconfigure(1, weight=1, uniform="cams")
        camera_area.grid_rowconfigure(0, weight=1)
        for col, (key, title, subtitle) in enumerate((
            ("fija", "CÁMARA FIJA", "Vista aérea · ArUco · TCP 6000"),
            ("movil", "CÁMARA MÓVIL", "Vista del brazo · Raspberry Pi"),
        )):
            panel = tk.Frame(camera_area, bg=CARD, padx=10, pady=10)
            panel.grid(row=0, column=col, sticky="nsew", padx=(0, 8) if col == 0 else (8, 0))
            panel.pack_propagate(False)
            tk.Label(panel, text=title, bg=CARD, fg=FG,
                     font=("Segoe UI", 13, "bold")).pack(anchor="w", padx=4)
            tk.Label(panel, text=subtitle, bg=CARD, fg=MUTED,
                     font=("Segoe UI", 9)).pack(anchor="w", padx=4, pady=(0, 7))
            canvas = tk.Label(panel, text="ESPERANDO VIDEO", bg=FRAME, fg=MUTED,
                              font=("Segoe UI", 13))
            canvas.pack(fill="both", expand=True)
            canvas.bind("<Configure>", lambda e, k=key: self._render(k))
            self.labels[key] = canvas
            status = tk.Label(panel, text="Conectando...", bg=CARD, fg=MUTED,
                              font=("Segoe UI", 9))
            status.pack(anchor="w", pady=(7, 0), padx=4)
            self.camera_status[key] = status

        terminal = tk.Frame(self.root, bg=CARD, padx=14, pady=9)
        terminal.pack(fill="both", expand=False, padx=18, pady=(0, 16))
        tk.Label(terminal, text="TERMINAL DEL CLIENTE  ·  COMANDOS Y RESPUESTAS",
                 bg=CARD, fg=FG, font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))
        text_area = tk.Frame(terminal, bg=FRAME)
        text_area.pack(fill="both", expand=True)
        self.output = tk.Text(text_area, height=11, bg=FRAME, fg=FG,
                              insertbackground=FG, font=("Consolas", 10),
                              relief="flat", padx=10, pady=8, wrap="word", state="disabled")
        scroll = tk.Scrollbar(text_area, command=self.output.yview)
        self.output.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.output.pack(side="left", fill="both", expand=True)
        self.output.tag_configure("tx", foreground="#74D6F7")
        self.output.tag_configure("rx", foreground="#A8F0C5")
        self.output.tag_configure("info", foreground=MUTED)
        self.output.tag_configure("err", foreground="#FF8792")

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
        self._button(entry_row, "AYUDA", self._help, "#425F86").pack(side="left", padx=(5, 0))

    @staticmethod
    def _button(parent, text, command, bg, padx=10):
        return tk.Button(parent, text=text, command=command, bg=bg, fg="white",
                         activebackground=bg, activeforeground="white", borderwidth=0,
                         font=("Segoe UI", 10, "bold"), padx=padx, pady=8, cursor="hand2")

    def _speed(self):
        try:
            return str(max(1, min(100, int(self.speed.get()))))
        except ValueError:
            return "40"

    def _start_client(self):
        try:
            self.client.start()  # Incluye PING inicial y receptor asíncrono.
        except Exception as exc:
            self._receive_message(f"[ERROR CLIENTE] {exc}")

    def _receive_message(self, msg):
        try:
            self.messages.put_nowait((msg, "rx"))
        except queue.Full:
            try:
                self.messages.get_nowait()
                self.messages.put_nowait((msg, "rx"))
            except queue.Empty:
                pass

    def _write_log(self, message, tag="info"):
        if self.closing and not self.root.winfo_exists():
            return
        stamp = datetime.now().strftime("%H:%M:%S")
        self.output.configure(state="normal")
        self.output.insert("end", f"[{stamp}] {message}\n", tag)
        # Acota memoria si la HMI permanece muchas horas abierta.
        if int(self.output.index("end-1c").split(".")[0]) > 1200:
            self.output.delete("1.0", "201.0")
        self.output.see("end")
        self.output.configure(state="disabled")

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
        self.client.send_command(clean)
        self._write_log(f"CLIENTE > {clean}", "tx")

    def emergency_stop(self):
        self.send("ALTO")
        self.command_entry.focus_set()

    def _emergency_shortcut(self, event):
        self.emergency_stop()
        return "break"

    def _help(self):
        self._write_log("Comandos: MANU | AUTO [X1 Y1 [X2 Y2] [X3 Y3]] | META X1 Y1 [X2 Y2] [X3 Y3] | "
                        "ADELANTE 40 | ATRAS 40 | GIRARD 30 | GIRARI 30 | GIROD 90 | GIROI 90 | "
                        "BRAZO 90 120 | BRAZOEXT | BRAZOH | ESTADO | ALTO | SALIR", "info")
        self._write_log("AUTO sin coordenadas solo activa modo AUTO. "
                        "Para navegar hasta 3 waypoints: AUTO 0.4 0.3 0.8 0.6 1.1 0.3.", "info")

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
            self._write_log(f"RASPBERRY < {message}", tag)

        for key, worker in self.workers.items():
            try:
                while True:
                    status = worker.statuses.get_nowait()
                    self.camera_status[key].configure(text=status,
                        fg=TEAL if status == "RECIBIENDO VIDEO" else "#F1C57B")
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
    parser = argparse.ArgumentParser(description="HMI con dos cámaras y terminal del rover")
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
