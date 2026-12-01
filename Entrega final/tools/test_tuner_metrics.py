"""Offline unit tests for tools/tuner.py plant identification & PID metrics."""
from __future__ import annotations

import math
import random
import unittest
from pathlib import Path
import sys

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import tuner


def _simulate_open_loop_turn(pwm: float, k_omega: float, u0: float, tau: float, L: float, dt: float = 1.0 / 75.0, duration_s: float = 1.4, noise: float = 0.25) -> list[tuner.TelemetryRow]:
    rng = random.Random(42 + int(pwm))
    rows: list[tuner.TelemetryRow] = []
    omega = 0.0
    yaw = 0.0
    eff_u = max(0.0, abs(pwm) - u0) * (1.0 if pwm >= 0 else -1.0)
    steps = int(duration_s / dt)
    for k in range(steps):
        t = k * dt
        if t >= L:
            omega += (k_omega * eff_u - omega) * (dt / tau)
        yaw += omega * dt
        noisy_yaw = yaw + rng.gauss(0.0, noise)
        rows.append(tuner.TelemetryRow(ms=t * 1000.0, setpoint=0.0, yaw=noisy_yaw, err=0.0, output=pwm, l_pct=int(pwm), r_pct=int(-pwm)))
    return rows


def _make_turn_trace(target: float, final_err: float, overshoot_pct: float, settle_s: float, duration_s: float = 5.5, dt: float = 1.0 / 75.0) -> list[tuner.TelemetryRow]:
    rows: list[tuner.TelemetryRow] = []
    steps = int(duration_s / dt)
    peak_extra = target * (overshoot_pct / 100.0)
    final_val = target - final_err
    for k in range(steps):
        t = k * dt
        if t < 0.8:
            frac = t / 0.8
            yaw = (target + peak_extra) * frac
        elif t < settle_s:
            decay = math.exp(-1.5 * (t - 0.8) / max(0.3, settle_s - 0.8))
            yaw = final_val + (target + peak_extra - final_val) * decay * math.cos(2.8 * (t - 0.8))
        else:
            yaw = final_val
        rows.append(tuner.TelemetryRow(ms=t * 1000.0, setpoint=target, yaw=yaw, err=target - yaw, output=0.0, l_pct=0, r_pct=0))
    return rows


class TunerTests(unittest.TestCase):
    def test_identify_turn_fopdt_recovers_gains_and_deadband(self):
        runs = [
            (45.0, _simulate_open_loop_turn(45.0, k_omega=1.4, u0=18.0, tau=0.22, L=0.07)),
            (65.0, _simulate_open_loop_turn(65.0, k_omega=1.4, u0=18.0, tau=0.22, L=0.07)),
            (85.0, _simulate_open_loop_turn(85.0, k_omega=1.4, u0=18.0, tau=0.22, L=0.07)),
        ]
        model = tuner.identify_turn_fopdt(runs)
        self.assertAlmostEqual(model["K_omega"], 1.4, delta=0.25)
        self.assertAlmostEqual(model["u0_pct"], 18.0, delta=6.0)
        self.assertGreater(model["pd_kp"], 0.1)
        self.assertGreater(model["pid_ki"], 0.0)
        self.assertGreater(model["pid_kd"], 0.0)

    def test_identify_straight_plant(self):
        bias_rows = _simulate_open_loop_turn(0.0, k_omega=1.0, u0=0.0, tau=0.2, L=0.05, duration_s=2.0)
        # Add constant drift of +4 deg/s in bias run
        bias_rows = [
            tuner.TelemetryRow(r.ms, 0.0, r.yaw + 4.0 * (r.ms / 1000.0), 0.0, 0.0, 50, 50)
            for r in bias_rows
        ]
        diff_rows = _simulate_open_loop_turn(15.0, k_omega=1.2, u0=0.0, tau=0.2, L=0.05, duration_s=1.8)
        diff_rows = [
            tuner.TelemetryRow(r.ms, 0.0, r.yaw + 4.0 * (r.ms / 1000.0), 0.0, 15.0, 50, 65)
            for r in diff_rows
        ]
        model = tuner.identify_straight_plant(bias_rows, diff_rows, diff_pwm=15.0)
        self.assertAlmostEqual(model["omega_bias_deg_s"], 4.0, delta=0.8)
        self.assertAlmostEqual(model["K_diff"], 1.2, delta=0.35)
        self.assertGreater(model["simc_kp"], 0.1)

    def test_turn_metrics_pass_within_user_thresholds(self):
        rows = _make_turn_trace(target=90.0, final_err=1.8, overshoot_pct=11.0, settle_s=4.6)
        m = tuner.compute_turn_metrics(rows, 90.0, done_reason="OK")
        self.assertTrue(m["passed"])
        self.assertTrue(m["in_ts_window"])
        self.assertLessEqual(abs(m["final_err_deg"]), 2.7)
        self.assertLessEqual(m["overshoot_pct"], 15.0)

    def test_turn_metrics_fail_on_overshoot_and_steady_error(self):
        rows_ov = _make_turn_trace(target=90.0, final_err=1.0, overshoot_pct=21.0, settle_s=4.5)
        m_ov = tuner.compute_turn_metrics(rows_ov, 90.0, done_reason="OK")
        self.assertFalse(m_ov["passed"])

        rows_err = _make_turn_trace(target=90.0, final_err=3.5, overshoot_pct=5.0, settle_s=4.5)
        m_err = tuner.compute_turn_metrics(rows_err, 90.0, done_reason="OK")
        self.assertFalse(m_err["passed"])

    def test_turn_metrics_small_angle_floor_2deg(self):
        # For 20 deg, 3% would be 0.6 deg, but floor is 2.0 deg
        rows = _make_turn_trace(target=20.0, final_err=1.6, overshoot_pct=10.0, settle_s=3.5)
        m = tuner.compute_turn_metrics(rows, 20.0, done_reason="OK")
        self.assertAlmostEqual(m["tol_deg"], 2.0, places=3)
        self.assertTrue(m["passed"])

    def test_straight_metrics_pass_and_obstacle_fail(self):
        rows_ok = [
            tuner.TelemetryRow(ms=i * 20.0, setpoint=0.0, yaw=2.2 * math.sin(i * 0.08) * math.exp(-i * 0.02), err=0.0, output=3.0, l_pct=48, r_pct=52)
            for i in range(150)
        ]
        m_ok = tuner.compute_straight_metrics(rows_ok, done_reason="OK")
        self.assertTrue(m_ok["passed"])

        m_obs = tuner.compute_straight_metrics(rows_ok, done_reason="OBS")
        self.assertFalse(m_obs["passed"])


if __name__ == "__main__":
    unittest.main()
