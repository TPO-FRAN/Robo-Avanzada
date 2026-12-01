#!/usr/bin/env python3
"""
tools/tuner.py — Plant Identification & Dual-PID Tuning CLI for ESP32 Rover (Entrega Final).

Works on Raspberry Pi 5 (Linux /dev/ttyUSB0) and Windows (COMx).
Communicates with `rover_firmware.ino` over 115200-baud UART using:
  - Read-only / config commands: GET_PID, SET_TURN, SET_STRAIGHT, SAVE_PID, RESET_PID, K, I, ?
  - Instrumented motor test commands: TEST_OL, TEST_TURN, TEST_STRAIGHT, X (emergency stop)
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import statistics
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, Sequence

DEFAULT_BAUD = 115200
LOGS_DIR = Path(__file__).resolve().parent / "logs"

# Performance acceptance criteria (agreed with user)
TURN_MIN_TOL_DEG = 2.0
TURN_MAX_ERR_PCT = 3.0
TURN_MAX_OVERSHOOT_PCT = 15.0
TURN_TARGET_TS_MIN_S = 3.0
TURN_TARGET_TS_MAX_S = 7.0

STRAIGHT_MAX_ESS_DEG = 3.0
STRAIGHT_MAX_PEAK_DEG = 6.0


@dataclass(frozen=True)
class TelemetryRow:
    ms: float
    setpoint: float
    yaw: float
    err: float
    output: float
    l_pct: int
    r_pct: int


def parse_csv_line(line: str) -> TelemetryRow | None:
    if not line.startswith("[CSV]"):
        return None
    body = line[5:].strip()
    parts = [p.strip() for p in body.split(",")]
    if len(parts) != 7:
        return None
    try:
        return TelemetryRow(
            ms=float(parts[0]),
            setpoint=float(parts[1]),
            yaw=float(parts[2]),
            err=float(parts[3]),
            output=float(parts[4]),
            l_pct=int(float(parts[5])),
            r_pct=int(float(parts[6])),
        )
    except ValueError:
        return None


def load_csv_file(path: str | Path) -> list[TelemetryRow]:
    rows: list[TelemetryRow] = []
    with open(path, "r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for item in reader:
            rows.append(
                TelemetryRow(
                    ms=float(item["ms"]),
                    setpoint=float(item["setpoint"]),
                    yaw=float(item["yaw"]),
                    err=float(item["err"]),
                    output=float(item["output"]),
                    l_pct=int(float(item["l_pct"])),
                    r_pct=int(float(item["r_pct"])),
                )
            )
    return rows


def save_csv_file(rows: Sequence[TelemetryRow], tag: str, logs_dir: Path = LOGS_DIR) -> Path:
    logs_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_tag = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in tag)
    out_path = logs_dir / f"{ts}_{safe_tag}.csv"
    with open(out_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["ms", "setpoint", "yaw", "err", "output", "l_pct", "r_pct"])
        for r in rows:
            writer.writerow([f"{r.ms:.1f}", f"{r.setpoint:.2f}", f"{r.yaw:.2f}", f"{r.err:.2f}", f"{r.output:.2f}", r.l_pct, r.r_pct])
    return out_path


def _moving_average(vals: Sequence[float], window: int = 3) -> list[float]:
    if not vals or window <= 1:
        return list(vals)
    half = window // 2
    out: list[float] = []
    n = len(vals)
    for i in range(n):
        lo = max(0, i - half)
        hi = min(n, i + half + 1)
        out.append(sum(vals[lo:hi]) / float(hi - lo))
    return out


def _estimate_rate_profile(rows: Sequence[TelemetryRow]) -> tuple[list[float], list[float]]:
    """Returns (time_s, smoothed_omega_deg_s) from yaw(ms) samples."""
    if len(rows) < 3:
        return [], []
    times = [r.ms / 1000.0 for r in rows]
    yaws = [r.yaw for r in rows]
    raw_omega: list[float] = []
    rate_times: list[float] = []
    for i in range(1, len(rows)):
        dt = times[i] - times[i - 1]
        if dt <= 1e-4:
            continue
        raw_omega.append((yaws[i] - yaws[i - 1]) / dt)
        rate_times.append(0.5 * (times[i] + times[i - 1]))
    return rate_times, _moving_average(raw_omega, window=5)


def _fit_linear_regression(xs: Sequence[float], ys: Sequence[float]) -> tuple[float, float]:
    """Fits y = slope * x + intercept. Returns (slope, intercept)."""
    if len(xs) < 2:
        return (ys[0] / xs[0], 0.0) if xs and abs(xs[0]) > 1e-6 else (0.0, 0.0)
    mx = sum(xs) / len(xs)
    my = sum(ys) / len(ys)
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    den = sum((x - mx) ** 2 for x in xs)
    if den <= 1e-9:
        return 0.0, my
    slope = num / den
    intercept = my - slope * mx
    return slope, intercept


def _extract_fopdt_from_rate(rows: Sequence[TelemetryRow]) -> dict[str, float]:
    """Estimates steady-state angular velocity omega_ss, tau, and dead-time L from a single step."""
    t_omega, omega = _estimate_rate_profile(rows)
    if len(omega) < 6:
        return {"omega_ss": 0.0, "tau": 0.25, "L": 0.08}

    tail_start = max(1, int(0.6 * len(omega)))
    omega_ss = statistics.median(omega[tail_start:])
    sign = 1.0 if omega_ss >= 0 else -1.0
    mag_ss = abs(omega_ss)
    if mag_ss < 1.0:
        return {"omega_ss": omega_ss, "tau": 0.25, "L": 0.10}

    mag_omega = [w * sign for w in omega]
    t_28 = None
    t_63 = None
    for t, w in zip(t_omega, mag_omega):
        if t_28 is None and w >= 0.283 * mag_ss:
            t_28 = t
        if t_63 is None and w >= 0.632 * mag_ss:
            t_63 = t
            break

    if t_28 is not None and t_63 is not None and t_63 > t_28:
        tau = max(0.05, 1.5 * (t_63 - t_28))
        dead_time = max(0.02, t_63 - tau)
    elif t_63 is not None:
        tau = max(0.08, 0.6 * t_63)
        dead_time = max(0.02, t_63 - tau)
    else:
        tau = 0.25
        dead_time = 0.08

    return {"omega_ss": omega_ss, "tau": tau, "L": dead_time}


def identify_turn_fopdt(
    runs: Sequence[tuple[float, Sequence[TelemetryRow]]],
    target_ts_s: float = 4.5,
) -> dict[str, float]:
    """
    Identifies integrating FOPDT turn dynamics:
      G_theta(s) = K_omega * exp(-L*s) / (s * (tau*s + 1))
    with effective deadband u0, and computes SIMC initial PD & PID gains.
    """
    if not runs:
        raise ValueError("Se requiere al menos una corrida en lazo abierto para identificar.")

    pwms: list[float] = []
    omegas: list[float] = []
    taus: list[float] = []
    dead_times: list[float] = []

    for pwm_val, rows in runs:
        fit = _extract_fopdt_from_rate(rows)
        pwms.append(abs(float(pwm_val)))
        omegas.append(abs(fit["omega_ss"]))
        taus.append(fit["tau"])
        dead_times.append(fit["L"])

    if len(pwms) >= 2 and max(pwms) - min(pwms) >= 5.0:
        k_omega, intercept = _fit_linear_regression(pwms, omegas)
        if k_omega <= 0.05:
            k_omega = max(0.1, sum(w / max(1.0, u) for u, w in zip(pwms, omegas)) / len(pwms))
            u0 = 0.0
        else:
            u0 = max(0.0, min(40.0, -intercept / k_omega))
    else:
        u0 = 0.0
        k_omega = max(0.1, omegas[0] / max(1.0, pwms[0]))

    tau = max(0.05, statistics.median(taus))
    L = max(0.02, statistics.median(dead_times))

    # SIMC for integrating + lag process: tau_c tuned for ts ~ 4.5s (ts ~ 4 * tau_c)
    tau_c = max(0.35, min(1.25, target_ts_s / 4.2), L + 0.2 * tau)
    kp_pd = 1.0 / (k_omega * (tau_c + L))
    kd_pd = kp_pd * tau

    # SIMC PID adds slow integral action (Ti = 4*(tau_c + L)) to remove stiction steady-state error
    ti_pid = max(2.0, 4.0 * (tau_c + L))
    kp_pid = 0.90 * kp_pd
    ki_pid = kp_pid / ti_pid
    kd_pid = 1.05 * kp_pid * tau

    return {
        "u0_pct": u0,
        "K_omega": k_omega,
        "tau_s": tau,
        "L_s": L,
        "tau_c_s": tau_c,
        "pd_kp": round(kp_pd, 3),
        "pd_ki": 0.0,
        "pd_kd": round(kd_pd, 3),
        "pid_kp": round(kp_pid, 3),
        "pid_ki": round(ki_pid, 3),
        "pid_kd": round(kd_pid, 3),
    }


def identify_straight_plant(
    bias_rows: Sequence[TelemetryRow],
    diff_rows: Sequence[TelemetryRow],
    diff_pwm: float,
) -> dict[str, float]:
    """
    Identifies straight-line heading drift & differential yaw dynamics from:
      1) Symmetric open-loop run (W speed speed) -> omega_bias, noise sigma
      2) Differential step run (W speed speed+diff) -> K_diff (deg/s per % diff), tau, L
    """
    bias_fit = _extract_fopdt_from_rate(bias_rows)
    diff_fit = _extract_fopdt_from_rate(diff_rows)

    _, bias_rates = _estimate_rate_profile(bias_rows)
    noise_sigma = 0.5
    if len(bias_rows) >= 5:
        diffs = [bias_rows[i].yaw - bias_rows[i - 1].yaw for i in range(1, len(bias_rows))]
        if len(diffs) >= 2:
            noise_sigma = max(0.1, statistics.pstdev(diffs) / math.sqrt(2.0))

    delta_omega = abs(diff_fit["omega_ss"] - bias_fit["omega_ss"])
    if delta_omega < 1.0:
        delta_omega = max(1.0, abs(diff_fit["omega_ss"]))
    k_diff = max(0.05, delta_omega / max(1.0, abs(float(diff_pwm))))
    tau = max(0.05, diff_fit["tau"])
    L = max(0.02, diff_fit["L"])

    # HeadingHold loop: target fast disturbance rejection without saturating +/-35% diff
    tau_c = max(0.30, 1.8 * L)
    kp = 1.0 / (k_diff * (tau_c + L))
    ti = max(1.5, 4.0 * (tau_c + L))
    ki = kp / ti
    kd = min(0.5, 0.5 * kp * tau)

    return {
        "omega_bias_deg_s": bias_fit["omega_ss"],
        "noise_sigma_deg": noise_sigma,
        "K_diff": k_diff,
        "tau_s": tau,
        "L_s": L,
        "simc_kp": round(min(10.0, kp), 3),
        "simc_ki": round(min(5.0, ki), 3),
        "simc_kd": round(min(2.0, kd), 3),
        "rate_samples": float(len(bias_rates)),
    }


def compute_turn_metrics(
    rows: Sequence[TelemetryRow],
    target_deg: float,
    done_reason: str = "OK",
) -> dict[str, float | int | bool | str]:
    if not rows:
        raise ValueError("No hay muestras CSV para calcular métricas de giro.")

    sp = abs(float(target_deg))
    t0 = rows[0].ms
    times = [(r.ms - t0) / 1000.0 for r in rows]
    yaws = [r.yaw for r in rows]
    errs = [sp - y for y in yaws]

    final_yaw = yaws[-1]
    final_err = sp - final_yaw
    final_err_pct = (abs(final_err) / sp * 100.0) if sp > 1e-6 else 0.0

    peak_yaw = max(yaws)
    overshoot_deg = max(0.0, peak_yaw - sp)
    overshoot_pct = (overshoot_deg / sp * 100.0) if sp > 1e-6 else 0.0

    # Rise time (10% -> 90%)
    t10 = next((t for t, y in zip(times, yaws) if y >= 0.10 * sp), None)
    t90 = next((t for t, y in zip(times, yaws) if y >= 0.90 * sp), None)
    rise_time = (t90 - t10) if (t10 is not None and t90 is not None) else times[-1]

    # Settling time inside +/- max(2.0 deg, 3% of setpoint)
    tol_deg = max(TURN_MIN_TOL_DEG, (TURN_MAX_ERR_PCT / 100.0) * sp)
    settling_time = times[-1]
    if abs(errs[-1]) <= tol_deg:
        last_out_idx = -1
        for i in range(len(errs) - 1, -1, -1):
            if abs(errs[i]) > tol_deg:
                last_out_idx = i
                break
        if last_out_idx == -1:
            settling_time = 0.0
        elif last_out_idx + 1 < len(times):
            settling_time = times[last_out_idx + 1]
    else:
        settling_time = float("inf")

    # Zero-crossing oscillations with 1.0 deg hysteresis to ignore magnetometer jitter
    oscillations = 0
    prev_sign = 0
    for e in errs:
        s = 1 if e > 1.0 else (-1 if e < -1.0 else 0)
        if s != 0:
            if prev_sign != 0 and s != prev_sign:
                oscillations += 1
            prev_sign = s

    duration_s = times[-1]
    err_ok = abs(final_err) <= tol_deg
    ov_ok = overshoot_pct <= TURN_MAX_OVERSHOOT_PCT
    ts_ok = math.isfinite(settling_time) and settling_time <= TURN_TARGET_TS_MAX_S and done_reason == "OK"
    in_ts_window = math.isfinite(settling_time) and (TURN_TARGET_TS_MIN_S <= settling_time <= TURN_TARGET_TS_MAX_S)
    passed = err_ok and ov_ok and ts_ok

    advice_parts: list[str] = []
    if not err_ok:
        advice_parts.append(
            f"Error final alto ({final_err:+.2f} deg, limite +/-{tol_deg:.2f} deg): "
            "incrementar Ki ligeramente (o Kp si no oscilo)."
        )
    if not ov_ok:
        advice_parts.append(
            f"Sobreimpulso alto ({overshoot_pct:.1f}% > {TURN_MAX_OVERSHOOT_PCT:.1f}%): "
            "reducir Kp 20% o subir Kd 25%."
        )
    if not math.isfinite(settling_time) or settling_time > TURN_TARGET_TS_MAX_S:
        advice_parts.append(
            f"Estabilizacion lenta ({settling_time:.2f}s > {TURN_TARGET_TS_MAX_S:.1f}s): "
            "subir Kp 15-20% (o bajar Kd si quedo sobreamortiguado)."
        )
    elif not in_ts_window and settling_time < TURN_TARGET_TS_MIN_S and passed:
        advice_parts.append(
            f"Asento rapido ({settling_time:.2f}s < {TURN_TARGET_TS_MIN_S:.1f}s) pero limpio y dentro de criterios."
        )
    if oscillations >= 4:
        advice_parts.append(f"Muchas oscilaciones ({oscillations}): reducir Kp/Ki y subir Kd.")
    if not advice_parts:
        advice_parts.append("Cumple todos los criterios de desempeno.")

    return {
        "target_deg": sp,
        "tol_deg": tol_deg,
        "final_yaw_deg": final_yaw,
        "final_err_deg": final_err,
        "final_err_pct": final_err_pct,
        "overshoot_deg": overshoot_deg,
        "overshoot_pct": overshoot_pct,
        "rise_time_s": rise_time,
        "settling_time_s": settling_time,
        "oscillations": oscillations,
        "duration_s": duration_s,
        "done_reason": done_reason,
        "in_ts_window": in_ts_window,
        "passed": passed,
        "advice": " ".join(advice_parts),
    }


def compute_straight_metrics(
    rows: Sequence[TelemetryRow],
    done_reason: str = "OK",
) -> dict[str, float | int | bool | str]:
    if not rows:
        raise ValueError("No hay muestras CSV para calcular métricas de línea recta.")

    t0 = rows[0].ms
    times = [(r.ms - t0) / 1000.0 for r in rows]
    # In M_TEST_STRAIGHT, yaw column records heading deviation (deg) and err = -yaw
    devs = [r.yaw for r in rows]
    final_dev = devs[-1]
    mean_dev = sum(devs) / len(devs)
    rms_dev = math.sqrt(sum(d * d for d in devs) / len(devs))
    peak_dev = max(abs(d) for d in devs)

    oscillations = 0
    prev_sign = 0
    for d in devs:
        s = 1 if d > 1.0 else (-1 if d < -1.0 else 0)
        if s != 0:
            if prev_sign != 0 and s != prev_sign:
                oscillations += 1
            prev_sign = s

    # Settling time into <= 3.0 deg band
    settling_time = float("inf")
    if abs(final_dev) <= STRAIGHT_MAX_ESS_DEG:
        last_out = -1
        for i in range(len(devs) - 1, -1, -1):
            if abs(devs[i]) > STRAIGHT_MAX_ESS_DEG:
                last_out = i
                break
        settling_time = 0.0 if last_out == -1 else (times[last_out + 1] if last_out + 1 < len(times) else times[-1])

    passed = (
        done_reason == "OK"
        and abs(final_dev) <= STRAIGHT_MAX_ESS_DEG
        and peak_dev <= STRAIGHT_MAX_PEAK_DEG
    )

    advice_parts: list[str] = []
    if done_reason != "OK":
        advice_parts.append(f"Prueba terminada por '{done_reason}' (verifica espacio libre o comando).")
    if abs(final_dev) > STRAIGHT_MAX_ESS_DEG:
        advice_parts.append(
            f"Desvio final {final_dev:+.2f} deg (> +/-{STRAIGHT_MAX_ESS_DEG:.1f} deg): "
            "subir Ki (compensar asimetria) o Kp."
        )
    if peak_dev > STRAIGHT_MAX_PEAK_DEG:
        advice_parts.append(
            f"Desvio pico {peak_dev:.2f} deg (> {STRAIGHT_MAX_PEAK_DEG:.1f} deg): "
            "subir Kp o Kd para reaccion mas rapida."
        )
    if oscillations >= 5:
        advice_parts.append(f"Zigzag excesivo ({oscillations} cruces): bajar Kp/Ki o subir Kd.")
    if not advice_parts:
        advice_parts.append("Trayectoria recta estable dentro de tolerancias.")

    return {
        "final_err_deg": final_dev,
        "mean_err_deg": mean_dev,
        "rms_err_deg": rms_dev,
        "peak_dev_deg": peak_dev,
        "settling_time_s": settling_time,
        "oscillations": oscillations,
        "duration_s": times[-1],
        "done_reason": done_reason,
        "passed": passed,
        "advice": " ".join(advice_parts),
    }


def detect_serial_port(preferred: str | None = None) -> str:
    import serial.tools.list_ports

    ports = [p.device for p in serial.tools.list_ports.comports()]
    if preferred:
        return preferred
    for p in ports:
        if "USB" in p or "ACM" in p:
            return p
    if ports:
        return ports[0]
    return "/dev/ttyUSB0" if os.name != "nt" else "COM3"


class RoverTunerSerial:
    """Safe UART wrapper for ESP32 rover_firmware.ino tuning & diagnostics."""

    def __init__(self, port: str | None = None, baud: int = DEFAULT_BAUD):
        import serial

        self.port = detect_serial_port(port)
        self.baud = baud
        self._ser = serial.Serial()
        self._ser.port = self.port
        self._ser.baudrate = self.baud
        self._ser.timeout = 0.1
        self._ser.write_timeout = 0.5
        self._ser.dsrdtr = False
        self._ser.rtscts = False
        self._ser.dtr = False
        self._ser.rts = False
        self._ser.open()
        self._ready_line = ""
        self._wait_for_ready(timeout=3.8)

    def _wait_for_ready(self, timeout: float = 3.8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = self._ser.readline(512)
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("[READY]"):
                self._ready_line = line
                time.sleep(0.05)
                self._ser.reset_input_buffer()
                return
        self._ser.reset_input_buffer()

    def send_emergency_stop(self):
        try:
            self._ser.write(b"X\n")
            self._ser.flush()
        except Exception:
            pass

    def close(self):
        try:
            self.send_emergency_stop()
            time.sleep(0.05)
            if os.name != "nt" and getattr(self._ser, "is_open", False) and getattr(self._ser, "fd", None) is not None:
                try:
                    import termios

                    termios.tcflush(self._ser.fd, termios.TCIOFLUSH)
                    attrs = termios.tcgetattr(self._ser.fd)
                    attrs[2] &= ~termios.HUPCL
                    termios.tcsetattr(self._ser.fd, termios.TCSANOW, attrs)
                except Exception:
                    pass
            self._ser.close()
        except Exception:
            pass

    def command_single(self, cmd: str, expected_prefixes: tuple[str, ...], timeout: float = 2.0) -> list[str]:
        self._ser.reset_input_buffer()
        self._ser.write(f"{cmd.strip()}\n".encode("ascii"))
        self._ser.flush()
        lines: list[str] = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = self._ser.readline(512)
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            lines.append(line)
            if line.startswith(expected_prefixes) or line.startswith("[ERROR]"):
                return lines
        return lines

    def ensure_imu_ready(self) -> bool:
        for attempt in range(2):
            lines = self.command_single("I", ("[IMU]",), timeout=1.5)
            for ln in lines:
                print(ln)
                if ln.startswith("[IMU]") and "ok=1" in ln:
                    return True
            if attempt == 0:
                time.sleep(0.15)
        return False

    def run_test(self, cmd: str, timeout_s: float) -> tuple[str, list[TelemetryRow], str]:
        """Runs TEST_OL / TEST_TURN / TEST_STRAIGHT and collects [CSV] lines until [TEST_DONE]."""
        self._ser.reset_input_buffer()
        self._ser.write(f"{cmd.strip()}\n".encode("ascii"))
        self._ser.flush()

        rows: list[TelemetryRow] = []
        ack_line = ""
        done_reason = "TIMEOUT_HOST"
        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:
            raw = self._ser.readline(512)
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("[ERROR]"):
                return ack_line, rows, line
            if line.startswith("[ACK]"):
                ack_line = line
                continue
            row = parse_csv_line(line)
            if row is not None:
                rows.append(row)
                continue
            if line.startswith("[TEST_DONE]"):
                parts = line[11:].strip().split("|")
                if len(parts) >= 2:
                    done_reason = parts[1]
                elif parts:
                    done_reason = parts[0]
                return ack_line, rows, done_reason

        self.send_emergency_stop()
        return ack_line, rows, done_reason


def _print_turn_summary(m: dict[str, float | int | bool | str], csv_path: Path):
    verdict = "PASS" if m["passed"] else "FAIL"
    ts_val = m["settling_time_s"]
    ts_str = f"{ts_val:.2f} s" if math.isfinite(float(ts_val)) else "NO ASENTO"
    print("\n=== RESULTADO SINTONIZACION GIRO ===")
    print(f"  Veredicto            : {verdict} (motivo fin: {m['done_reason']})")
    print(f"  Setpoint / Final     : {m['target_deg']:.1f} deg / {m['final_yaw_deg']:.2f} deg")
    print(f"  Error final (ess)    : {m['final_err_deg']:+.2f} deg ({m['final_err_pct']:.2f}% | lim +/-{m['tol_deg']:.2f} deg)")
    print(f"  Sobreimpulso (Mp)    : {m['overshoot_deg']:.2f} deg ({m['overshoot_pct']:.2f}% | lim <= {TURN_MAX_OVERSHOOT_PCT:.1f}%)")
    print(f"  Tiempo subida (tr)   : {m['rise_time_s']:.2f} s")
    print(f"  Tiempo estab. (ts)   : {ts_str} (meta {TURN_TARGET_TS_MIN_S:.0f}-{TURN_TARGET_TS_MAX_S:.0f} s)")
    print(f"  Oscilaciones         : {m['oscillations']} | Duracion: {m['duration_s']:.2f} s")
    print(f"  Log CSV              : {csv_path}")
    print(f"  Diagnostico          : {m['advice']}")


def _print_straight_summary(m: dict[str, float | int | bool | str], csv_path: Path):
    verdict = "PASS" if m["passed"] else "FAIL"
    ts_val = m["settling_time_s"]
    ts_str = f"{ts_val:.2f} s" if math.isfinite(float(ts_val)) else "NO ASENTO"
    print("\n=== RESULTADO SINTONIZACION LINEA RECTA ===")
    print(f"  Veredicto            : {verdict} (motivo fin: {m['done_reason']})")
    print(f"  Error final (ess)    : {m['final_err_deg']:+.2f} deg (lim +/-{STRAIGHT_MAX_ESS_DEG:.1f} deg)")
    print(f"  Desvio RMS / Medio   : {m['rms_err_deg']:.2f} deg / {m['mean_err_deg']:+.2f} deg")
    print(f"  Desvio pico maximo   : {m['peak_dev_deg']:.2f} deg (lim <= {STRAIGHT_MAX_PEAK_DEG:.1f} deg)")
    print(f"  Tiempo estab. (ts)   : {ts_str}")
    print(f"  Oscilaciones         : {m['oscillations']} | Duracion: {m['duration_s']:.2f} s")
    print(f"  Log CSV              : {csv_path}")
    print(f"  Diagnostico          : {m['advice']}")


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Identificador de planta y sintonizador PID para ESP32 Rover (Entrega Final)"
    )
    parser.add_argument("--port", default=None, help="Puerto serial (auto-detecta si se omite)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"Baudrate (default {DEFAULT_BAUD})")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("info", help="Lectura segura (sin motores): GET_PID, K, I, ?")
    sub.add_parser("get-pid", help="Consulta parametros PID activos y estado NVS")
    sub.add_parser("save-pid", help="Guarda PIDs actuales de giro y recta en NVS")
    sub.add_parser("reset-pid", help="Restaura PIDs de fabrica en NVS")
    sub.add_parser("stop", help="Envia paro de emergencia X")

    p_st = sub.add_parser("set-turn", help="Actualiza Kp Ki Kd [tol] del PID de giro en RAM")
    p_st.add_argument("--kp", type=float, required=True)
    p_st.add_argument("--ki", type=float, required=True)
    p_st.add_argument("--kd", type=float, required=True)
    p_st.add_argument("--tol", type=float, default=None)
    p_st.add_argument("--save", action="store_true", help="Guardar inmediatamente en NVS")

    p_ss = sub.add_parser("set-straight", help="Actualiza Kp Ki Kd [tol] del PID de recta en RAM")
    p_ss.add_argument("--kp", type=float, required=True)
    p_ss.add_argument("--ki", type=float, required=True)
    p_ss.add_argument("--kd", type=float, required=True)
    p_ss.add_argument("--tol", type=float, default=None)
    p_ss.add_argument("--save", action="store_true", help="Guardar inmediatamente en NVS")

    p_id_t = sub.add_parser("identify-turn", help="Identificacion en lazo abierto de la planta de giro")
    p_id_t.add_argument("--pwms", default="45,65,85", help="Lista de PWM separados por coma (ej. 45,65,85)")
    p_id_t.add_argument("--duration", type=int, default=1400, help="Duracion de cada escalon en ms (<=4000)")
    p_id_t.add_argument("--dir", choices=["R", "L"], default="R", help="Sentido de giro")
    p_id_t.add_argument("--pause", type=float, default=1.2, help="Pausa entre escalones en segundos")

    p_id_s = sub.add_parser("identify-straight", help="Identificacion en lazo abierto de sesgo y ganancia diferencial")
    p_id_s.add_argument("--speed", type=int, default=50, help="Velocidad base (%)")
    p_id_s.add_argument("--diff", type=int, default=15, help="Diferencial de prueba (%)")
    p_id_s.add_argument("--duration", type=int, default=2000, help="Duracion de cada corrida en ms (<=4000)")
    p_id_s.add_argument("--pause", type=float, default=1.5, help="Pausa entre corridas en segundos")

    p_tt = sub.add_parser("tune-turn", help="Prueba en lazo cerrado del PID de giro")
    p_tt.add_argument("--kp", type=float, default=None)
    p_tt.add_argument("--ki", type=float, default=None)
    p_tt.add_argument("--kd", type=float, default=None)
    p_tt.add_argument("--tol", type=float, default=None)
    p_tt.add_argument("--deg", type=float, default=90.0, help="Angulo (+ der, - izq)")
    p_tt.add_argument("--timeout", type=int, default=8000, help="Timeout ms (<=10000)")

    p_ts = sub.add_parser("tune-straight", help="Prueba en lazo cerrado del PID de linea recta")
    p_ts.add_argument("--kp", type=float, default=None)
    p_ts.add_argument("--ki", type=float, default=None)
    p_ts.add_argument("--kd", type=float, default=None)
    p_ts.add_argument("--tol", type=float, default=None)
    p_ts.add_argument("--speed", type=int, default=50, help="Velocidad (+ adelante, - atras)")
    p_ts.add_argument("--duration", type=int, default=4000, help="Duracion ms (<=12000)")

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    link = RoverTunerSerial(port=args.port, baud=args.baud)

    def _sigint_handler(_sig, _frame):
        link.send_emergency_stop()
        raise KeyboardInterrupt()

    prev_handler = signal.signal(signal.SIGINT, _sigint_handler)
    try:
        if link._ready_line:
            print(f"[UART] {link._ready_line} en {link.port}")
        else:
            print(f"[UART] Conectado a {link.port} @ {link.baud}")

        if args.cmd == "info":
            for c, pfx in (("GET_PID", ("[PID]",)), ("K", ("[CAL]",)), ("I", ("[IMU]",)), ("?", ("[STATUS]",))):
                for ln in link.command_single(c, pfx, timeout=1.5):
                    print(ln)
            return 0

        if args.cmd == "get-pid":
            for ln in link.command_single("GET_PID", ("[PID]",)):
                print(ln)
            return 0

        if args.cmd == "save-pid":
            for ln in link.command_single("SAVE_PID", ("[ACK] SAVE_PID",)):
                print(ln)
            return 0

        if args.cmd == "reset-pid":
            for ln in link.command_single("RESET_PID", ("[ACK] RESET_PID",)):
                print(ln)
            return 0

        if args.cmd == "stop":
            for ln in link.command_single("X", ("[ACK] X",)):
                print(ln)
            return 0

        if args.cmd == "set-turn":
            cmd = f"SET_TURN {args.kp:.4f} {args.ki:.4f} {args.kd:.4f}"
            if args.tol is not None:
                cmd += f" {args.tol:.3f}"
            for ln in link.command_single(cmd, ("[ACK] SET_TURN",)):
                print(ln)
            if args.save:
                for ln in link.command_single("SAVE_PID", ("[ACK] SAVE_PID",)):
                    print(ln)
            return 0

        if args.cmd == "set-straight":
            cmd = f"SET_STRAIGHT {args.kp:.4f} {args.ki:.4f} {args.kd:.4f}"
            if args.tol is not None:
                cmd += f" {args.tol:.3f}"
            for ln in link.command_single(cmd, ("[ACK] SET_STRAIGHT",)):
                print(ln)
            if args.save:
                for ln in link.command_single("SAVE_PID", ("[ACK] SAVE_PID",)):
                    print(ln)
            return 0

        if args.cmd == "identify-turn":
            if not link.ensure_imu_ready():
                print("[ERROR] IMU no responde (ok=0); prueba cancelada sin mover motores.")
                return 2
            pwms = [int(x.strip()) for x in args.pwms.split(",") if x.strip()]
            runs: list[tuple[float, list[TelemetryRow]]] = []
            for idx, pwm in enumerate(pwms):
                l_pct = pwm if args.dir == "R" else -pwm
                r_pct = -pwm if args.dir == "R" else pwm
                ack, rows, reason = link.run_test(f"TEST_OL {l_pct} {r_pct} {args.duration}", timeout_s=args.duration / 1000.0 + 2.5)
                csv_path = save_csv_file(rows, f"id_turn_{args.dir}_{pwm}")
                print(f"[OL {idx+1}/{len(pwms)}] {ack} -> {len(rows)} muestras ({reason}) -> {csv_path}")
                runs.append((float(pwm), rows))
                if idx + 1 < len(pwms):
                    time.sleep(args.pause)

            model = identify_turn_fopdt(runs)
            print("\n=== MODELO IDENTIFICADO (PLANTA DE GIRO) ===")
            print(f"  Zona muerta estatica u0 : {model['u0_pct']:.2f} % PWM")
            print(f"  Ganancia velocidad K_w  : {model['K_omega']:.3f} deg/s per % PWM")
            print(f"  Constante tiempo tau    : {model['tau_s']:.3f} s")
            print(f"  Tiempo muerto L         : {model['L_s']:.3f} s")
            print(f"  SIMC PD sugerido        : --kp {model['pd_kp']} --ki 0 --kd {model['pd_kd']}")
            print(f"  SIMC PID sugerido       : --kp {model['pid_kp']} --ki {model['pid_ki']} --kd {model['pid_kd']}")
            return 0

        if args.cmd == "identify-straight":
            if not link.ensure_imu_ready():
                print("[ERROR] IMU no responde (ok=0); prueba cancelada sin mover motores.")
                return 2
            spd = int(args.speed)
            diff = int(args.diff)
            r_diff = max(-100, min(100, spd + diff))
            ack1, rows_bias, reason1 = link.run_test(f"TEST_OL {spd} {spd} {args.duration}", timeout_s=args.duration / 1000.0 + 2.5)
            p1 = save_csv_file(rows_bias, f"id_straight_bias_{spd}")
            print(f"[OL 1/2] {ack1} -> {len(rows_bias)} muestras ({reason1}) -> {p1}")
            time.sleep(args.pause)
            ack2, rows_diff, reason2 = link.run_test(f"TEST_OL {spd} {r_diff} {args.duration}", timeout_s=args.duration / 1000.0 + 2.5)
            p2 = save_csv_file(rows_diff, f"id_straight_diff_{spd}_{r_diff}")
            print(f"[OL 2/2] {ack2} -> {len(rows_diff)} muestras ({reason2}) -> {p2}")

            model = identify_straight_plant(rows_bias, rows_diff, float(r_diff - spd))
            print("\n=== MODELO IDENTIFICADO (LINEA RECTA) ===")
            print(f"  Sesgo natural omega_bias: {model['omega_bias_deg_s']:+.2f} deg/s")
            print(f"  Ruido magnetometro      : {model['noise_sigma_deg']:.2f} deg")
            print(f"  Ganancia diferencial Kd : {model['K_diff']:.3f} deg/s per %")
            print(f"  tau / L                 : {model['tau_s']:.3f} s / {model['L_s']:.3f} s")
            print(f"  SIMC PID sugerido       : --kp {model['simc_kp']} --ki {model['simc_ki']} --kd {model['simc_kd']}")
            return 0

        if args.cmd == "tune-turn":
            if not link.ensure_imu_ready():
                print("[ERROR] IMU no responde (ok=0); prueba cancelada sin mover motores.")
                return 2
            if args.kp is not None and args.ki is not None and args.kd is not None:
                set_cmd = f"SET_TURN {args.kp:.4f} {args.ki:.4f} {args.kd:.4f}"
                if args.tol is not None:
                    set_cmd += f" {args.tol:.3f}"
                for ln in link.command_single(set_cmd, ("[ACK] SET_TURN",)):
                    print(ln)
            ack, rows, reason = link.run_test(f"TEST_TURN {args.deg:.1f} {args.timeout}", timeout_s=args.timeout / 1000.0 + 2.5)
            print(f"[TEST] {ack} -> {len(rows)} muestras ({reason})")
            csv_path = save_csv_file(rows, f"tune_turn_{args.deg:+.0f}")
            metrics = compute_turn_metrics(rows, args.deg, done_reason=reason)
            _print_turn_summary(metrics, csv_path)
            return 0

        if args.cmd == "tune-straight":
            if not link.ensure_imu_ready():
                print("[ERROR] IMU no responde (ok=0); prueba cancelada sin mover motores.")
                return 2
            if args.kp is not None and args.ki is not None and args.kd is not None:
                set_cmd = f"SET_STRAIGHT {args.kp:.4f} {args.ki:.4f} {args.kd:.4f}"
                if args.tol is not None:
                    set_cmd += f" {args.tol:.3f}"
                for ln in link.command_single(set_cmd, ("[ACK] SET_STRAIGHT",)):
                    print(ln)
            ack, rows, reason = link.run_test(f"TEST_STRAIGHT {args.speed} {args.duration}", timeout_s=args.duration / 1000.0 + 2.5)
            print(f"[TEST] {ack} -> {len(rows)} muestras ({reason})")
            csv_path = save_csv_file(rows, f"tune_straight_{args.speed:+d}")
            metrics = compute_straight_metrics(rows, done_reason=reason)
            _print_straight_summary(metrics, csv_path)
            return 0

        return 1
    finally:
        signal.signal(signal.SIGINT, prev_handler)
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
