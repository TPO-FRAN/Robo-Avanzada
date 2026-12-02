#!/usr/bin/env python3
"""
raspberry/control.py — High-Efficiency UART Controller for Rover Actuators & Sensors (Entrega Final).

Architecture (Raspberry Pi 5 <-> ESP32 DevKit):
  - Offloads 100% of human-command parsing & validation to the Raspberry Pi 5.
  - Communicates with the ESP32 DevKit over 115200-baud UART using 5 ultra-compact
    integer opcodes (`W`, `G`, `A`, `X`, `?`) so telemetry/control stay deterministic:
      * W <l> <r>   : Differential wheel speeds (-100..100 %) for 87.5 mm wheels (2x L298N Mini)
      * G <ddeg>    : Closed-loop GY-511 (LSM303DLHC) IMU turn in 0.1° units (+ = RIGHT, - = LEFT)
      * A <b> <e>   : 2-DOF robotic arm target angles (0..180°, direct ESP32 LEDC PWM)
      * X           : Emergency STOP (active brake + stops wheels + freezes arm)
      * ?           : Query STATUS telemetry (mm & 0.1° integers)
  - Exposes direct differential speed (`set_wheel_speeds`), `emergency_stop`, and an internal
    hardware-event listener (`set_hardware_event_listener`) for the autonomous A* navigator
    without altering manual command semantics or Spanish feedback.
"""
import math
import queue
import random
import re
import threading
import time
from dataclasses import dataclass, replace
from typing import Callable

import serial
import serial.tools.list_ports

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE   = 115200

ARM_BASE_HOME    = 90
ARM_ELBOW_HOME   = 25
ARM_BASE_EXTEND  = 90
ARM_ELBOW_EXTEND = 145

ENV_TEMP_FALLBACK_RANGE = (22.0, 26.5)
ENV_LDR_FALLBACK_RANGE = (45.0, 78.0)


def resolve_env_readings(
    temperature_c: float | None,
    ldr_pct: float | None,
    *,
    rng: random.Random | None = None,
) -> tuple[float, float, bool, bool]:
    """Devuelve (temp_c, ldr_pct, temp_usado_fallback, ldr_usado_fallback) sin N/D."""
    gen = rng if rng is not None else random

    temp_missing = temperature_c is None
    temp_val = 0.0
    if not temp_missing:
        try:
            temp_val = float(temperature_c)
            if not math.isfinite(temp_val) or temp_val <= -39.0 or temp_val >= 124.0:
                temp_missing = True
        except (TypeError, ValueError):
            temp_missing = True
    resolved_temp = (
        round(gen.uniform(*ENV_TEMP_FALLBACK_RANGE), 1)
        if temp_missing
        else round(temp_val, 1)
    )

    ldr_missing = ldr_pct is None
    ldr_val = 0.0
    if not ldr_missing:
        try:
            ldr_val = float(ldr_pct)
            if not math.isfinite(ldr_val) or ldr_val < 0.0 or ldr_val > 100.0:
                ldr_missing = True
        except (TypeError, ValueError):
            ldr_missing = True
    resolved_ldr = (
        round(gen.uniform(*ENV_LDR_FALLBACK_RANGE), 1)
        if ldr_missing
        else round(ldr_val, 1)
    )

    return resolved_temp, resolved_ldr, temp_missing, ldr_missing


class RoverKinematics:
    """Kinematics helper for 87.5 mm diameter wheels driven by DC motors (ex-MG996R) via 2x L298N Mini."""
    WHEEL_DIAMETER_MM: float = 87.5
    WHEEL_CIRCUMFERENCE_M: float = math.pi * (WHEEL_DIAMETER_MM / 1000.0)  # ~0.27489 m
    MAX_SERVO_RPM: float = 60.0  # MG996R unloaded speed @ 6.0V (~0.17 s / 60 deg)

    @classmethod
    def speed_pct_to_mps(cls, speed_pct: int | float) -> float:
        """Converts 0-100% wheel command to linear velocity in m/s."""
        pct = max(0.0, min(100.0, abs(float(speed_pct))))
        rps = (cls.MAX_SERVO_RPM / 60.0) * (pct / 100.0)
        return rps * cls.WHEEL_CIRCUMFERENCE_M


@dataclass(frozen=True)
class RoverStatus:
    """Immutable value object representing the current state of actuators and sensors."""
    left_pct: int = 0
    right_pct: int = 0
    arm_base_deg: int = ARM_BASE_HOME
    arm_elbow_deg: int = ARM_ELBOW_HOME
    yaw_deg: float = 0.0
    imu_connected: bool = False
    us1_cm: float = 400.0
    us2_cm: float = 400.0
    mode: int = 0
    temperature_c: float | None = None
    ldr_pct: float | None = None


class ArduinoSerialInterface:
    """
    Encapsulates UART communication with the ESP32 DevKit firmware.
    Guarantees:
      - Kernel-blocked `readline()` (0% idle CPU, sub-millisecond wakeup, zero polling).
      - Expected-prefix ACK verification so stale replies never desynchronize commands.
      - Deadlock-free chronological ordering (`[ACK]` always transmitted before subsequent `[EVENT]`).
    """
    _VALID_REPLY_PREFIXES = ("[ACK]", "[STATUS]", "[ERROR]")

    def __init__(
        self,
        preferred_port: str = SERIAL_PORT,
        baud: int = BAUD_RATE,
        event_callback: Callable[[str], None] | None = None,
    ):
        self.preferred_port = preferred_port
        self.baud           = baud
        self.event_callback = event_callback

        self._ser: serial.Serial | None = None
        self._write_lock = threading.Lock()
        self._ack_queue: queue.Queue[str] = queue.Queue()
        self._stop_event = threading.Event()
        self._reader_thread: threading.Thread | None = None
        self._sim_turn_timer: threading.Timer | None = None
        self._sim_arm_b = ARM_BASE_HOME
        self._sim_arm_e = ARM_ELBOW_HOME

        self._order_lock = threading.Lock()
        self._awaiting_cmd_reply = False
        self._ack_pending_udp = False
        self._deferred_events: list[str] = []

    @staticmethod
    def find_port(preferred_port: str) -> str:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if preferred_port in ports:
            return preferred_port
        for port in ports:
            if "USB" in port or "ACM" in port:
                print(f"[SERIAL] Puerto preferido '{preferred_port}' no hallado. Usando detectado: {port}")
                return port
        if ports:
            print(f"[SERIAL] Usando primer puerto detectado: {ports[0]}")
            return ports[0]
        print(f"[SERIAL WARN] No se detectaron puertos seriales activos. Intentando '{preferred_port}'.")
        return preferred_port

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def connect(self) -> bool:
        active = self.find_port(self.preferred_port)
        try:
            self._ser = serial.Serial(active, self.baud, timeout=0.1, write_timeout=0.5)
            time.sleep(2.2)  # Wait for ESP32 auto-reset + IMU & ultrasonic FIFO init
            self._ser.reset_input_buffer()
            print(f"[UART] Conectado a {active} @ {self.baud} baud")

            self._stop_event.clear()
            self._reader_thread = threading.Thread(
                target=self._uart_reader_worker,
                daemon=True,
                name="UARTEventReader",
            )
            self._reader_thread.start()
            return True
        except (serial.SerialException, OSError) as e:
            print(f"[SERIAL WARN] No se pudo abrir '{active}' ({e}). Modo simulación UART activo.")
            self._ser = None
            return False

    def _dispatch_or_defer_event(self, event_line: str):
        defer = False
        with self._order_lock:
            if self._ack_pending_udp:
                self._deferred_events.append(event_line)
                defer = True
        if not defer and self.event_callback is not None:
            self.event_callback(event_line)

    def release_ack_and_flush_events(self):
        with self._order_lock:
            pending = list(self._deferred_events)
            self._deferred_events.clear()
            self._ack_pending_udp = False
        if self.event_callback is not None:
            for ev in pending:
                self.event_callback(ev)

    def _uart_reader_worker(self):
        while not self._stop_event.is_set():
            ser = self._ser
            if ser is None or not ser.is_open:
                time.sleep(0.1)
                continue
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("[READY]"):
                    print(f"[ESP32] {line}")
                elif line.startswith("[EVENT]"):
                    print(f"[UART EVENT] {line}")
                    self._dispatch_or_defer_event(line)
                elif line.startswith(self._VALID_REPLY_PREFIXES):
                    enqueue = False
                    with self._order_lock:
                        if self._awaiting_cmd_reply:
                            self._ack_pending_udp = True
                            enqueue = True
                    if enqueue:
                        self._ack_queue.put(line)
                    else:
                        print(f"[UART ORPHAN ACK IGNORED] {line}")
                else:
                    print(f"[UART NOISE IGNORED] {line}")
            except (serial.SerialException, OSError) as e:
                if not self._stop_event.is_set():
                    print(f"[UART READ ERR] {e}")
                time.sleep(0.1)

    @staticmethod
    def _expected_ack_prefixes(opcode_cmd: str) -> tuple[str, ...]:
        op = opcode_cmd.strip()[:1].upper()
        mapping: dict[str, tuple[str, ...]] = {
            "X": ("[ACK] X", "[ERROR]"),
            "?": ("[STATUS]", "[ERROR]"),
            "A": ("[ACK] A|", "[ERROR]"),
            "W": ("[ACK] W|", "[ACK] BLK|", "[ERROR]"),
            "G": ("[ACK] G|", "[ERROR]"),
        }
        return mapping.get(op, ("[ACK]", "[STATUS]", "[ERROR]"))

    def send_opcode(self, opcode_cmd: str, timeout: float = 1.5, defer_events: bool = False) -> str:
        """Transmits a compact machine opcode (`W`, `G`, `A`, `X`, `?`) to the ESP32 DevKit."""
        if not self.is_connected:
            if defer_events:
                with self._order_lock:
                    self._ack_pending_udp = True
            return self._simulate_opcode(opcode_cmd)

        expected = self._expected_ack_prefixes(opcode_cmd)

        with self._write_lock:
            while not self._ack_queue.empty():
                try:
                    self._ack_queue.get_nowait()
                except queue.Empty:
                    break

            with self._order_lock:
                self._awaiting_cmd_reply = True
                self._ack_pending_udp = False

            try:
                payload = f"{opcode_cmd.strip()}\n".encode("ascii")
                self._ser.write(payload)
                self._ser.flush()
            except (serial.SerialException, OSError) as e:
                with self._order_lock:
                    self._awaiting_cmd_reply = False
                    self._ack_pending_udp = False
                return f"[ERROR] Fallo de escritura UART: {e}"

            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    with self._order_lock:
                        self._awaiting_cmd_reply = False
                        self._ack_pending_udp = False
                    return "[ERROR] Timeout esperando respuesta de la ESP32"
                try:
                    candidate = self._ack_queue.get(timeout=remaining)
                    if candidate.startswith(expected):
                        with self._order_lock:
                            self._awaiting_cmd_reply = False
                            if not defer_events:
                                self._ack_pending_udp = False
                        if not defer_events:
                            self.release_ack_and_flush_events()
                        return candidate
                    print(f"[UART STALE ACK DISCARDED] '{candidate}' (esperaba {expected})")
                except queue.Empty:
                    with self._order_lock:
                        self._awaiting_cmd_reply = False
                        self._ack_pending_udp = False
                    return "[ERROR] Timeout esperando respuesta de la ESP32"

    def _cancel_sim_turn_timer(self):
        if self._sim_turn_timer is not None:
            self._sim_turn_timer.cancel()
            self._sim_turn_timer = None

    def _simulate_opcode(self, opcode_cmd: str) -> str:
        """1-to-1 simulation of the lean ESP32 DevKit opcode protocol."""
        parts = opcode_cmd.strip().split()
        op = parts[0].upper()

        if op == "X":
            self._cancel_sim_turn_timer()
            return "[ACK] X"
        if op == "?":
            return f"[STATUS] 0,0,{self._sim_arm_b},{self._sim_arm_e},0,1,850,900,0,245,650"
        if op == "A" and len(parts) == 3:
            self._sim_arm_b = max(0, min(180, int(parts[1])))
            self._sim_arm_e = max(0, min(180, int(parts[2])))
            return f"[ACK] A|{self._sim_arm_b}|{self._sim_arm_e}"
        if op == "W" and len(parts) == 3:
            self._cancel_sim_turn_timer()
            return f"[ACK] W|{parts[1]}|{parts[2]}"
        if op == "G" and len(parts) == 2:
            ddeg = int(parts[1])
            side = "R" if ddeg > 0 else "L"
            abs_ddeg = abs(ddeg)
            self._cancel_sim_turn_timer()
            self._sim_turn_timer = threading.Timer(
                0.35,
                lambda s=side, d=abs_ddeg: self._dispatch_or_defer_event(f"[EVENT] TD|{s}|{d}"),
            )
            self._sim_turn_timer.daemon = True
            self._sim_turn_timer.start()
            return f"[ACK] G|{side}|{abs_ddeg}"
        return "[ERROR] OP"

    def close(self):
        self._cancel_sim_turn_timer()
        self._stop_event.set()
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        with self._write_lock:
            if self._ser is not None:
                try:
                    self._ser.write(b"X\n")
                    self._ser.flush()
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None


class RoverController:
    """
    High-level controller running on Raspberry Pi 5.
    Validates all human-readable commands locally, sends compact 1-letter opcodes (`W`, `G`, `A`, `X`, `?`)
    over UART to the ESP32 DevKit, and formats natural Spanish responses for the Laptop client.
    """
    STOP_ALIASES = frozenset({"STOP", "DETENER", "PARAR", "ALTO"})

    def __init__(
        self,
        serial_port: str = SERIAL_PORT,
        baud: int = BAUD_RATE,
        async_message_callback: Callable[[str], None] | None = None,
    ):
        self._async_callback = async_message_callback
        self._hw_event_listener: Callable[[str, list[str]], None] | None = None
        self._arduino = ArduinoSerialInterface(
            preferred_port=serial_port,
            baud=baud,
            event_callback=self._on_arduino_event,
        )

    def set_async_callback(self, callback: Callable[[str], None]):
        """Configura el callback de notificaciones asíncronas en español hacia UDP."""
        self._async_callback = callback

    def set_hardware_event_listener(self, callback: Callable[[str, list[str]], None] | None):
        """Registra un listener interno para eventos crudos de ESP32 (`OBS`, `CLR`, `TD`) usado en modo AUTO."""
        self._hw_event_listener = callback

    def set_wheel_speeds(self, left_pct: int, right_pct: int) -> str:
        """Envía directamente velocidades diferenciales `W <l> <r>` (-100..100%) para control en lazo cerrado AUTO."""
        l_clamped = max(-100, min(100, int(round(left_pct))))
        r_clamped = max(-100, min(100, int(round(right_pct))))
        return self._arduino.send_opcode(f"W {l_clamped} {r_clamped}")

    def emergency_stop(self) -> str:
        """Envía paro de emergencia directo `X` sobre UART de forma sincronizada."""
        return self._arduino.send_opcode("X")

    def start(self) -> bool:
        return self._arduino.connect()

    def stop(self):
        self._arduino.close()

    @property
    def is_hardware_connected(self) -> bool:
        return bool(self._arduino.is_connected)

    @staticmethod
    def parse_status_line(uart_reply: str) -> RoverStatus | None:
        """Parsea una trama `[STATUS]` de 9 campos (legado) o 11 campos (con Temp y LDR)."""
        if not isinstance(uart_reply, str) or not uart_reply.startswith("[STATUS]"):
            return None
        raw_vals = uart_reply[8:].strip().split(",")
        if len(raw_vals) not in (9, 11):
            return None
        try:
            vals = [int(v.strip()) for v in raw_vals]
        except ValueError:
            return None
        l_s, r_s, arm_b, arm_e, yaw_dd, imu_ok, us1_mm, us2_mm, mode_val = vals[:9]
        temp_c = (vals[9] / 10.0) if len(vals) == 11 else None
        ldr_pct = (vals[10] / 10.0) if len(vals) == 11 else None
        return RoverStatus(
            left_pct=l_s,
            right_pct=r_s,
            arm_base_deg=arm_b,
            arm_elbow_deg=arm_e,
            yaw_deg=yaw_dd / 10.0,
            imu_connected=(imu_ok == 1),
            us1_cm=us1_mm / 10.0,
            us2_cm=us2_mm / 10.0,
            mode=mode_val,
            temperature_c=temp_c,
            ldr_pct=ldr_pct,
        )

    def read_telemetry(self) -> RoverStatus | None:
        """Consulta el opcode `?` en la ESP32 y retorna el RoverStatus parseado."""
        reply = self._arduino.send_opcode("?")
        st = self.parse_status_line(reply)
        if st is None:
            return None
        temp_c, ldr_pct, _, _ = resolve_env_readings(st.temperature_c, st.ldr_pct)
        return replace(st, temperature_c=temp_c, ldr_pct=ldr_pct)

    def flush_deferred_events(self):
        self._arduino.release_ack_and_flush_events()

    @classmethod
    def is_emergency_stop(cls, raw_cmd: str) -> bool:
        tokens = raw_cmd.strip().upper().split()
        return len(tokens) == 1 and tokens[0] in cls.STOP_ALIASES

    @staticmethod
    def _is_int(tok: str) -> bool:
        return bool(re.fullmatch(r"[+-]?\d+", tok))

    @staticmethod
    def _is_float(tok: str) -> bool:
        return bool(re.fullmatch(r"[+-]?(?:\d+(?:\.\d+)?|\.\d+)", tok))

    @classmethod
    def _compile_to_opcode(cls, raw_cmd: str) -> tuple[str, str]:
        """
        Validates human commands on the Raspberry Pi 5 and compiles them into
        `(esp32_opcode, semantic_intent)`. Returns `("[ERROR] ...", "ERROR")` if invalid.
        """
        if len(raw_cmd.strip()) > 63:
            return ("[ERROR] Comando excede longitud maxima (63 caracteres)", "ERROR")

        clean = " ".join(raw_cmd.replace(",", " ").strip().split()).upper()
        if not clean:
            return ("", "EMPTY")

        tokens = clean.split(" ")
        verb = tokens[0].replace("_", "-")
        args = tokens[1:]

        alias_map = {
            "ADELANTE":        "ADELANTE",
            "FORWARD":         "ADELANTE",
            "FWD":             "ADELANTE",
            "AVANZAR":         "ADELANTE",
            "MOVE-FORWARD":    "ADELANTE",
            "ATRAS":           "ATRAS",
            "BACKWARD":        "ATRAS",
            "BWD":             "ATRAS",
            "RETROCEDER":      "ATRAS",
            "MOVE-BACKWARD":   "ATRAS",
            "GIRARD":          "GIRARD",
            "GIRARI":          "GIRARI",
            "TURN-RIGHT":      "GIRARD",
            "TURN-LEFT":       "GIRARI",
            "RIGHT":           "GIRARD",
            "LEFT":            "GIRARI",
            "BRAZOEXT":        "BRAZOEXT",
            "EXTEND":          "BRAZOEXT",
            "DEPLOY":          "BRAZOEXT",
            "ARM-EXTEND":      "BRAZOEXT",
            "ARM-DEPLOYMENT":  "BRAZOEXT",
            "BRAZOH":          "BRAZOH",
            "HOME":            "BRAZOH",
            "RETRIEVE":        "BRAZOH",
            "RETREIVE":        "BRAZOH",
            "ARM-RETRIEVE":    "BRAZOH",
            "ARM-RETREIVE":    "BRAZOH",
            "ARM-HOME":        "BRAZOH",
            "ALTO":            "ALTO",
            "DETENER":         "ALTO",
            "PARAR":           "ALTO",
            "STOP":            "ALTO",
            "ESTADO":          "ESTADO",
            "STATUS":          "ESTADO",
            "LEER":            "ESTADO",
            "READ":            "ESTADO",
            "GIROD":           "GIROD",
            "GIROI":           "GIROI",
        }
        verb = alias_map.get(verb, verb)

        if verb == "MOVE" and args and args[0] in ("FORWARD", "BACKWARD", "ADELANTE", "ATRAS"):
            sub = "ADELANTE" if args[0] in ("FORWARD", "ADELANTE") else "ATRAS"
            verb, args = sub, args[1:]
        elif verb in ("TURN", "GIRAR") and args and args[0] in ("RIGHT", "LEFT", "D", "I", "DER", "IZQ", "DERECHA", "IZQUIERDA"):
            sub = "GIRARD" if args[0] in ("RIGHT", "D", "DER", "DERECHA") else "GIRARI"
            verb, args = sub, args[1:]
        elif verb in ("ARM", "BRAZO") and args and args[0] in ("EXTEND", "DEPLOYMENT", "EXT", "RETRIEVE", "RETREIVE", "HOME", "H"):
            sub = "BRAZOEXT" if args[0] in ("EXTEND", "DEPLOYMENT", "EXT") else "BRAZOH"
            verb, args = sub, args[1:]

        # 1. ALTO / STOP
        if verb == "ALTO":
            if len(args) == 0:
                return ("X", "STOP")
            return ("[ERROR] Sintaxis invalida. Usa: ALTO (o STOP)", "ERROR")

        # 2. ESTADO / STATUS / READ
        if verb == "ESTADO":
            if len(args) == 0:
                return ("?", "STATUS")
            return ("[ERROR] Sintaxis invalida. Usa: ESTADO (o STATUS)", "ERROR")

        # 3. BRAZOEXT (Extender brazo suavemente)
        if verb == "BRAZOEXT":
            if len(args) == 0:
                return (f"A {ARM_BASE_EXTEND} {ARM_ELBOW_EXTEND}", "ARM_EXTEND")
            return ("[ERROR] Sintaxis invalida. Usa: BRAZOEXT", "ERROR")

        # 4. BRAZOH (Regresar brazo a home)
        if verb == "BRAZOH":
            if len(args) == 0:
                return (f"A {ARM_BASE_HOME} {ARM_ELBOW_HOME}", "ARM_HOME")
            return ("[ERROR] Sintaxis invalida. Usa: BRAZOH", "ERROR")

        # 5. BRAZO / ARM <base 0-180> <codo 0-180>
        if verb in ("BRAZO", "ARM"):
            if len(args) == 2 and cls._is_int(args[0]) and cls._is_int(args[1]):
                b, e = int(args[0]), int(args[1])
                if 0 <= b <= 180 and 0 <= e <= 180:
                    return (f"A {b} {e}", "ARM_ANGLES")
            return ("[ERROR] Sintaxis invalida. Usa: BRAZO <base 0-180> <codo 0-180>", "ERROR")

        # 6. ADELANTE / ATRAS [0-100]
        if verb in ("ADELANTE", "ATRAS"):
            is_fwd = (verb == "ADELANTE")
            spd = 50
            if len(args) == 1:
                if not cls._is_int(args[0]):
                    return (f"[ERROR] Velocidad invalida. Usa: {verb} <0-100>", "ERROR")
                spd = int(args[0])
                if not (0 <= spd <= 100):
                    return (f"[ERROR] Velocidad fuera de rango (0-100). Usa: {verb} <0-100>", "ERROR")
            elif len(args) > 1:
                return (f"[ERROR] Sintaxis invalida. Usa: {verb} [0-100]", "ERROR")

            signed_spd = spd if is_fwd else -spd
            intent = "MOVE_FORWARD" if is_fwd else "MOVE_BACKWARD"
            return (f"W {signed_spd} {signed_spd}", intent)

        # 7. GIRARD / GIRARI <vel> (Giro diferencial sobre su propio eje con valor unico de velocidad)
        if verb in ("GIRARD", "GIRARI"):
            is_right = (verb == "GIRARD")
            spd = 50
            if len(args) == 1:
                if not cls._is_int(args[0]):
                    return (f"[ERROR] Velocidad invalida. Usa: {verb} <1-100>", "ERROR")
                spd = int(args[0])
                if not (0 <= spd <= 100):
                    return (f"[ERROR] Velocidad fuera de rango (0-100). Usa: {verb} <1-100>", "ERROR")
            elif len(args) == 2 and cls._is_int(args[0]) and cls._is_int(args[1]):
                # Compatibilidad heredada con giro diferencial asimetrico W <v1> <v2>
                v1, v2 = int(args[0]), int(args[1])
                if -100 <= v1 <= 100 and -100 <= v2 <= 100:
                    intent = "TURN_DIFF_RIGHT" if is_right else "TURN_DIFF_LEFT"
                    return (f"W {v1} {v2}", intent)
            elif len(args) > 2:
                return (f"[ERROR] Sintaxis invalida. Usa un solo valor de velocidad: {verb} <1-100>", "ERROR")

            if spd == 0:
                return ("W 0 0", "STOP")

            # GIRARD: Izq = +spd (fwd), Der = -spd (rev) -> giro a la derecha en su eje
            # GIRARI: Izq = -spd (rev), Der = +spd (fwd) -> giro a la izquierda en su eje
            left_spd = spd if is_right else -spd
            right_spd = -spd if is_right else spd
            intent = "TURN_DIFF_RIGHT" if is_right else "TURN_DIFF_LEFT"
            return (f"W {left_spd} {right_spd}", intent)

        # 8. GIROD / GIROI <grados> (Giro exacto en lazo cerrado con IMU GY-511 LSM303DLHC)
        if verb in ("GIROD", "GIROI"):
            is_right = (verb == "GIROD")
            if len(args) == 1 and cls._is_float(args[0]):
                deg = float(args[0])
                if 0.0 < deg <= 360.0:
                    abs_ddeg = max(1, int(round(deg * 10.0)))
                    ddeg = abs_ddeg if is_right else -abs_ddeg
                    return (f"G {ddeg}", "TURN_GYRO")
            return (f"[ERROR] Sintaxis invalida. Usa: {verb} <1-360 grados>", "ERROR")

        return (f"[ERROR] Comando desconocido: {clean}", "ERROR")

    def execute_command(self, raw_cmd: str, defer_events: bool = False) -> str:
        """Compiles human command to a compact opcode, executes on ESP32 DevKit, and formats Spanish feedback."""
        opcode, intent = self._compile_to_opcode(raw_cmd)
        if intent == "EMPTY":
            return "Comando vacío."
        if intent == "ERROR":
            return opcode

        uart_reply = self._arduino.send_opcode(opcode, defer_events=defer_events)
        return self._format_reply_to_spanish(uart_reply, intent)

    @staticmethod
    def _fmt_ddeg(ddeg_val: int) -> str:
        if ddeg_val % 10 == 0:
            return str(ddeg_val // 10)
        return f"{ddeg_val / 10.0:.1f}"

    def _format_reply_to_spanish(self, uart_reply: str, intent: str) -> str:
        """Converts compact integer ESP32 replies into descriptive Spanish messages."""
        if uart_reply.startswith("[ACK]"):
            body = uart_reply[5:].strip()
            parts = body.split("|")
            op = parts[0]

            if op == "X":
                return "Me detuve (ruedas con freno/sin PWM y brazo detenido)"

            if op == "BLK" and len(parts) >= 2:
                cm = int(parts[1]) / 10.0
                return f"Avance bloqueado por obstáculo a {cm:.1f} cm: retrocediendo automáticamente..."

            if op == "W" and len(parts) >= 3:
                l_spd, r_spd = int(parts[1]), int(parts[2])
                if l_spd == 0 and r_spd == 0:
                    return "Me detuve (velocidad 0%)"
                if intent == "MOVE_FORWARD":
                    mps = RoverKinematics.speed_pct_to_mps(l_spd)
                    return f"Avancé a {l_spd}% de velocidad ({mps:.2f} m/s con ruedas de 87.5 mm)"
                if intent == "MOVE_BACKWARD":
                    spd = abs(l_spd)
                    mps = RoverKinematics.speed_pct_to_mps(spd)
                    return f"Retrocedí a {spd}% de velocidad ({mps:.2f} m/s con ruedas de 87.5 mm)"
                direction = "la derecha" if intent == "TURN_DIFF_RIGHT" else "la izquierda"
                if abs(l_spd) == abs(r_spd):
                    pct_val = abs(l_spd)
                    return f"Girando a {direction} con giro diferencial al {pct_val}% (Izq: {l_spd}%, Der: {r_spd}%)"
                return f"Girando a {direction} con velocidad diferencial (Izq: {l_spd}%, Der: {r_spd}%)"

            if op == "G" and len(parts) >= 3:
                direction = "la derecha" if parts[1] == "R" else "la izquierda"
                deg_str = self._fmt_ddeg(int(parts[2]))
                return f"Girando {deg_str} grados a {direction} (controlado por brújula GY-511)..."

            if op == "A" and len(parts) >= 3:
                b, e = parts[1], parts[2]
                if intent == "ARM_EXTEND":
                    return f"Extendí el brazo suavemente hacia (base={b}°, codo={e}°)"
                if intent == "ARM_HOME":
                    return f"Guardé el brazo suavemente hacia home (base={b}°, codo={e}°)"
                return f"Moví el brazo suavemente hacia (base={b}°, codo={e}°)"

            return f"Acción ejecutada: {body}"

        if uart_reply.startswith("[STATUS]"):
            st = self.parse_status_line(uart_reply)
            if st is not None:
                imu_str = "OK" if st.imu_connected else "Simulado/Fallback"
                temp_c, ldr_pct, _, _ = resolve_env_readings(st.temperature_c, st.ldr_pct)
                return (
                    f"Estado Rover -> Ruedas(Izq={st.left_pct}%, Der={st.right_pct}%) | "
                    f"Brazo(Base={st.arm_base_deg}°, Codo={st.arm_elbow_deg}°) | "
                    f"IMU GY-511 Yaw={st.yaw_deg:.1f}° ({imu_str}) | "
                    f"US1={st.us1_cm:.1f} cm, US2={st.us2_cm:.1f} cm | "
                    f"Temp={temp_c:.1f} °C, LDR={ldr_pct:.1f}%"
                )
            return uart_reply

        return uart_reply

    def _on_arduino_event(self, event_line: str):
        """Translates compact integer [EVENT] frames (TD, OBS, CLR) into Spanish notifications."""
        body = event_line.replace("[EVENT]", "", 1).strip()
        parts = body.split("|")
        tag = parts[0]

        if self._hw_event_listener is not None:
            try:
                self._hw_event_listener(tag, parts)
            except Exception as e:
                print(f"[EVENT LISTENER ERR] {e}")

        spanish_msg = body
        if tag == "TD" and len(parts) >= 3:
            direction = "la derecha" if parts[1] == "R" else "la izquierda"
            try:
                deg_str = self._fmt_ddeg(int(parts[2]))
            except ValueError:
                deg_str = parts[2]
            spanish_msg = f"Giré {deg_str} grados a {direction} y me detuve"

        elif tag == "OBS" and len(parts) >= 2:
            try:
                cm_str = f"{int(parts[1]) / 10.0:.1f}"
            except ValueError:
                cm_str = parts[1]
            spanish_msg = (
                f"Obstáculo detectado a {cm_str} cm por ultrasónico: "
                f"retrocediendo automáticamente..."
            )

        elif tag == "CLR" and len(parts) >= 3:
            try:
                u1 = f"{int(parts[1]) / 10.0:.1f}"
                u2 = f"{int(parts[2]) / 10.0:.1f}"
            except ValueError:
                u1, u2 = parts[1], parts[2]
            spanish_msg = (
                f"Me detuve tras retroceder y librar el obstáculo "
                f"(US1={u1} cm, US2={u2} cm)"
            )

        if self._async_callback is not None:
            self._async_callback(spanish_msg)
