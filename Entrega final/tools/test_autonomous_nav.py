#!/usr/bin/env python3
"""
tools/test_autonomous_nav.py — Pruebas Unitarias y de Integración para Navegación Autónoma (Entrega Final).

Descripción de pruebas:
  1. `AStarPlanner`: rutas en 4 y 8 direcciones sobre cuadrícula métrica configurable,
     evasión de obstáculos, prevención de *corner-cutting* diagonal, conversión metros <-> celdas
     y verificación de eficiencia frente a Dijkstra (exploración <= nodos).
  2. Geometría de cámara ArUco (`camera_rot_to_cart_deg` y `compute_wheel_speeds`):
     comprueba signos de giro diferencial ante la convención +Y-abajo de `CamaraBueno.py`.
  3. Integración Loopback completa (`UDPRoverServer` + cliente UDP + simulador `CamaraBueno.py` TCP):
     - Modo inicial `MANU` ejecuta comandos manuales (`ADELANTE`, `ALTO`).
     - Conexión TCP de cámara y envío de pose JSON.
     - Cambio a `AUTO <x> <y>`, bloqueo de comandos manuales de ruedas, envío de `W l r` y parada
       al llegar al radio `<= 0.05 m`.
     - Pérdida de ArUco (`detected=False`) detiene el rover inmediatamente (`X`).
     - Evento ultrasónico `OBS` -> `CLR` pausa comandos `W` y replanifica.
     - `MANU` y `ALTO` cancelan inmediatamente una misión `AUTO` activa.
  4. `RoverControlClient`: verifica alternancia local de `_nav_mode` (`MANU` <-> `AUTO` <-> `ALTO`).
"""
import heapq
import json
import math
import socket
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
RASP_DIR = ROOT / "raspberry"
LAPTOP_DIR = ROOT / "laptop"
for p in (str(RASP_DIR), str(LAPTOP_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from control import RoverController  # noqa: E402
from navigation import (  # noqa: E402
    AStarPlanner,
    AutonomousNavigator,
    camera_rot_to_cart_deg,
)
from server import UDPRoverServer  # noqa: E402
from client import RoverControlClient  # noqa: E402


def _dijkstra_nodes_explored(planner: AStarPlanner, start: tuple[int, int], goal: tuple[int, int]) -> int:
    """Referencia Dijkstra para validar que A* explora <= nodos que Dijkstra."""
    pq = [(0.0, start)]
    dist = {start: 0.0}
    closed = set()
    while pq:
        cost, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            return len(closed)
        for nb, step_c in planner._neighbors(*cur):
            nc = cost + step_c
            if nb not in dist or nc < dist[nb]:
                dist[nb] = nc
                heapq.heappush(pq, (nc, nb))
    return len(closed)


class TestAStarPlanner(unittest.TestCase):
    """Pruebas del planificador A* sobre cuadrícula métrica configurable."""

    def test_4_and_8_dir_paths_avoid_obstacles_and_corner_cutting(self):
        obstacles = [(1, 1), (2, 1), (3, 1)]
        p8 = AStarPlanner(width_m=1.2, height_m=1.2, cell_size_m=0.20, obstacles=obstacles, use_diagonals=True)
        res8 = p8.find_path((0, 0), (3, 3))
        self.assertTrue(res8["success"])
        for cell in res8["path"]:
            self.assertNotIn(cell, obstacles)
        # Verificar ausencia de corner-cutting diagonal en pasos diagonales
        for a, b in zip(res8["path"], res8["path"][1:]):
            dr, dc = b[0] - a[0], b[1] - a[1]
            if abs(dr) == 1 and abs(dc) == 1:
                self.assertTrue(p8.is_valid_cell(a[0] + dr, a[1]))
                self.assertTrue(p8.is_valid_cell(a[0], a[1] + dc))

        p4 = AStarPlanner(width_m=1.2, height_m=1.2, cell_size_m=0.20, obstacles=obstacles, use_diagonals=False)
        res4 = p4.find_path((0, 0), (3, 3))
        self.assertTrue(res4["success"])
        self.assertGreaterEqual(res4["gridCost"], res8["gridCost"])

    def test_astar_explores_no_more_nodes_than_dijkstra(self):
        obstacles = [(2, 3), (2, 4), (5, 7), (6, 7), (7, 7), (8, 2), (8, 3)]
        planner = AStarPlanner(width_m=2.0, height_m=2.0, cell_size_m=0.20, obstacles=obstacles, use_diagonals=True)
        res = planner.find_path((0, 0), (9, 9))
        self.assertTrue(res["success"])
        dijk_nodes = _dijkstra_nodes_explored(planner, (0, 0), (9, 9))
        self.assertLessEqual(res["nodesExplored"], dijk_nodes)

    def test_metric_conversion_and_waypoint_simplification(self):
        planner = AStarPlanner(width_m=2.0, height_m=2.0, cell_size_m=0.20, obstacles=[], use_diagonals=True)
        self.assertEqual(planner.meters_to_cell(0.05, 0.05), (0, 0))
        self.assertEqual(planner.meters_to_cell(1.85, 1.85), (9, 9))
        plan = planner.plan_meters(0.10, 0.10, 1.30, 1.30)
        self.assertTrue(plan["success"])
        self.assertEqual(plan["waypoints"][-1], (1.3, 1.3))
        self.assertEqual(len(plan["waypoints"]), 1)  # Diagonal recta colineal simplificada

    def test_turn_penalty_and_line_of_sight_reduce_turns(self):
        # Con turn_penalty > 0 en espacio libre con ángulo, A* evita zigzags (<= 1 cambio de dirección)
        planner = AStarPlanner(width_m=2.0, height_m=2.0, cell_size_m=0.20, obstacles=[], use_diagonals=True)
        res = planner.find_path((0, 0), (3, 6))
        self.assertTrue(res["success"])
        dirs = [
            (b[0] - a[0], b[1] - a[1])
            for a, b in zip(res["path"], res["path"][1:])
        ]
        turn_count = sum(1 for d1, d2 in zip(dirs, dirs[1:]) if d1 != d2)
        self.assertLessEqual(turn_count, 1)

        # String-pulling con línea de vista en espacio libre elimina el quiebre intermedio
        plan_free = planner.plan_meters(0.10, 0.10, 1.30, 0.70)
        self.assertTrue(plan_free["success"])
        self.assertEqual(len(plan_free["waypoints"]), 1)
        self.assertEqual(plan_free["waypoints"][0], (1.3, 0.7))

        # Con obstáculo intermedio, rodea el obstáculo sin atravesar celdas bloqueadas
        obs_planner = AStarPlanner(
            width_m=2.0, height_m=2.0, cell_size_m=0.20,
            obstacles=[(1, 2), (2, 2), (3, 2)], use_diagonals=True,
        )
        plan_obs = obs_planner.plan_meters(0.10, 0.50, 1.10, 0.50)
        self.assertTrue(plan_obs["success"])
        self.assertGreater(len(plan_obs["waypoints"]), 1)
        for wx, wy in plan_obs["waypoints"]:
            cell = obs_planner.meters_to_cell(wx, wy)
            self.assertTrue(obs_planner.is_valid_cell(*cell))


class TestCameraAnglesAndSteering(unittest.TestCase):
    """Pruebas de conversión de ángulo de CamaraBueno.py y dirección de giro diferencial."""

    def test_camera_rotation_conversion_and_turn_direction(self):
        # Si el rover apunta hacia +X (rotacion=0 -> theta_cart=0) y el objetivo está en +Y (90°),
        # debe girar a la izquierda (izq < der).
        self.assertAlmostEqual(camera_rot_to_cart_deg(0.0), 0.0)
        l, r = AutonomousNavigator.compute_wheel_speeds(0.5, 0.5, 0.0, 0.5, 1.2, 0.7)
        self.assertLess(l, 0)
        self.assertGreater(r, 0)

        # En CamaraBueno (+Y abajo), rotacion=+90° significa que apunta hacia -Y en cartesiano (-90°).
        # Si el objetivo está en +X (0°), el objetivo está a la izquierda (+90° desde -90°).
        self.assertAlmostEqual(camera_rot_to_cart_deg(90.0), -90.0)
        l2, r2 = AutonomousNavigator.compute_wheel_speeds(0.5, 0.5, 90.0, 1.2, 0.5, 0.7)
        self.assertLess(l2, 0)
        self.assertGreater(r2, 0)

        # Con rotacion=0° (+X) y objetivo en -Y (-90°), debe girar a la derecha (izq > 0, der < 0).
        l3, r3 = AutonomousNavigator.compute_wheel_speeds(0.5, 0.5, 0.0, 0.5, 0.0, 0.5)
        self.assertGreater(l3, 0)
        self.assertLess(r3, 0)

        # Giro en sitio (|err_deg| > 25°) debe quedar acotado en [30, 55]
        for l_t, r_t in ((l, r), (l2, r2), (l3, r3)):
            self.assertGreaterEqual(abs(l_t), 30)
            self.assertLessEqual(abs(l_t), 55)
            self.assertEqual(l_t, -r_t)

        # Error de 30° usa exactamente 30% y error de 120° satura en 55%
        l_min, r_min = AutonomousNavigator.compute_wheel_speeds(0.0, 0.0, 0.0, math.cos(math.radians(30)), math.sin(math.radians(30)), 1.0)
        self.assertEqual((l_min, r_min), (-30, 30))
        l_max, r_max = AutonomousNavigator.compute_wheel_speeds(0.0, 0.0, 0.0, -0.5, 0.866, 1.0)
        self.assertEqual((l_max, r_max), (-55, 55))

    def test_proportional_slowdown_near_goal(self):
        # Lejos de la meta (0.50 m > 0.35 m) debe avanzar más rápido que cerca (0.10 m)
        l_far, r_far = AutonomousNavigator.compute_wheel_speeds(0.0, 0.0, 0.0, 0.50, 0.0, 0.50)
        l_near, r_near = AutonomousNavigator.compute_wheel_speeds(0.0, 0.0, 0.0, 0.10, 0.0, 0.10)
        self.assertIsInstance(l_far, int)
        self.assertIsInstance(r_far, int)
        self.assertIsInstance(l_near, int)
        self.assertIsInstance(r_near, int)
        self.assertGreater(l_far, l_near)
        self.assertGreater(r_far, r_near)
        self.assertGreaterEqual(l_near, 50)
        self.assertLessEqual(l_far, 100)
        self.assertGreaterEqual(r_near, 50)
        self.assertLessEqual(r_far, 100)


class RecordingController(RoverController):
    """Subclase de RoverController en modo simulación UART que registra opcodes enviados."""

    def __init__(self):
        super().__init__(serial_port="COM_NON_EXISTENT_TEST")
        self.sent_opcodes: list[str] = []
        # Forzar modo simulación determinista incluso si hay puertos COM conectados en el equipo
        self._arduino.connect = lambda: False  # type: ignore[method-assign]
        self._orig_send = self._arduino.send_opcode

        def _spy_send(opcode_cmd: str, timeout: float = 1.5, defer_events: bool = False) -> str:
            self.sent_opcodes.append(opcode_cmd)
            return self._orig_send(opcode_cmd, timeout=timeout, defer_events=defer_events)

        self._arduino.send_opcode = _spy_send  # type: ignore[method-assign]


class TestLoopbackAutonomousIntegration(unittest.TestCase):
    """Pruebas de integración loopback UDP + TCP cámara + control + navegación A*."""

    def setUp(self):
        self.ctrl = RecordingController()
        self.ctrl.start()  # Activa modo simulación UART
        planner = AStarPlanner(width_m=2.0, height_m=2.0, cell_size_m=0.20, obstacles=[], use_diagonals=True)
        self.server = UDPRoverServer(
            controller=self.ctrl,
            udp_ip="127.0.0.1",
            udp_port=0,
            camera_port=0,
            planner=planner,
        )
        self.server.start()
        self.udp_port = self.server._sock.getsockname()[1]
        self.cam_port = self.server._cam_sock.getsockname()[1]

        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.settimeout(2.0)

    def tearDown(self):
        self.udp_sock.close()
        self.server.shutdown()
        self.ctrl.stop()

    def _udp_cmd(self, cmd: str, expected_substr: str | None = None) -> str:
        self.udp_sock.sendto(cmd.encode("utf-8"), ("127.0.0.1", self.udp_port))
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            data, _ = self.udp_sock.recvfrom(2048)
            txt = data.decode("utf-8", errors="replace").strip()
            if txt and (expected_substr is None or expected_substr in txt):
                return txt
        raise TimeoutError(f"Sin respuesta UDP esperada para '{cmd}'")

    def _connect_cam(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.connect(("127.0.0.1", self.cam_port))
        return sock

    @staticmethod
    def _send_cam_pose(
        sock: socket.socket,
        x: float,
        y: float,
        rot: float,
        detected: bool = True,
        *,
        zona_m: list[float] | None = None,
        dentro_zona: bool | None = None,
        aruco_visible: bool | None = None,
    ):
        pose: dict[str, object] = {"x": x, "y": y, "rotacion": rot, "detected": detected}
        if zona_m is not None:
            vis = detected if aruco_visible is None else aruco_visible
            inside = True if dentro_zona is None else dentro_zona
            pose["detected"] = bool(vis and inside)
            pose["aruco_visible"] = bool(vis)
            pose["dentro_zona"] = bool(inside)
            pose["zona_m"] = list(zona_m)
        payload = {"image": "", "pose": pose}
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))

    def test_manual_default_auto_mission_and_preemption(self):
        # 1. Modo inicial MANU permite comandos cotidianos
        self.assertEqual(self.server.nav_mode, "MANU")
        ping_reply = self._udp_cmd("PING")
        self.assertIn("Modo=MANU", ping_reply)

        fwd_reply = self._udp_cmd("ADELANTE 45")
        self.assertIn("Avancé a 45%", fwd_reply)
        stop_reply = self._udp_cmd("ALTO")
        self.assertIn("Me detuve", stop_reply)

        # 2. Conectar cámara TCP simulada (CamaraBueno.py)
        cam = self._connect_cam()
        try:
            self._send_cam_pose(cam, 0.20, 0.20, 0.0, detected=True)
            time.sleep(0.15)
            pose = self.server.get_camera_pose()
            self.assertTrue(pose["connected"])
            self.assertTrue(pose["detected"])

            # 3. Iniciar misión AUTO hacia (1.00, 0.20)
            self.ctrl.sent_opcodes.clear()
            auto_reply = self._udp_cmd("AUTO 1.00 0.20")
            self.assertIn("[AUTO] Ruta A* calculada", auto_reply)
            self.assertEqual(self.server.nav_mode, "AUTO")

            # Comandos manuales de tracción deben ser bloqueados en AUTO
            blocked = self._udp_cmd("ADELANTE 50")
            self.assertIn("Modo AUTO activo", blocked)

            # Esperar comandos W emitidos por el navegador
            time.sleep(0.25)
            self.assertTrue(any(op.startswith("W ") for op in self.ctrl.sent_opcodes))

            # Simular evento OBS -> pausa comandos W (refrescando pose para no disparar timeout)
            self._send_cam_pose(cam, 0.20, 0.20, 0.0, detected=True)
            self.ctrl._on_arduino_event("[EVENT] OBS|150")
            time.sleep(0.15)
            idx_during_obs = len(self.ctrl.sent_opcodes)
            self._send_cam_pose(cam, 0.20, 0.20, 0.0, detected=True)
            time.sleep(0.25)
            self.assertFalse(
                any(op.startswith("W ") for op in self.ctrl.sent_opcodes[idx_during_obs:])
            )
            self.ctrl._on_arduino_event("[EVENT] CLR|300|300")
            self._send_cam_pose(cam, 0.30, 0.20, 0.0, detected=True)
            time.sleep(0.25)

            # A 8 cm (0.92 vs 1.00) todavía no debe detenerse (> 5 cm)
            self._send_cam_pose(cam, 0.92, 0.20, 0.0, detected=True)
            time.sleep(0.20)
            self.assertTrue(self.server.navigator.is_running)

            # Simular llegada dentro del radio de 5 cm (4 cm <= 5 cm)
            self._send_cam_pose(cam, 0.96, 0.20, 0.0, detected=True)
            deadline = time.monotonic() + 2.0
            while self.server.navigator.is_running and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertFalse(self.server.navigator.is_running)
            self.assertEqual(self.ctrl.sent_opcodes[-1], "X")

            # 4. Pérdida de marcador ArUco detiene inmediatamente con X
            self._send_cam_pose(cam, 0.20, 0.20, 0.0, detected=True)
            time.sleep(0.1)
            self._udp_cmd("AUTO 1.20 0.20", expected_substr="[AUTO] Ruta A* calculada")
            time.sleep(0.2)
            self.ctrl.sent_opcodes.clear()
            self._send_cam_pose(cam, 0.20, 0.20, 0.0, detected=False)
            time.sleep(0.25)
            self.assertIn("X", self.ctrl.sent_opcodes)

            # 5. Cambio a MANU cancela misión y devuelve el control manual
            manu_reply = self._udp_cmd("MANU", expected_substr="Modo MANU activado")
            self.assertIn("Modo MANU activado", manu_reply)
            self.assertEqual(self.server.nav_mode, "MANU")
            self.assertFalse(self.server.navigator.is_running)
            self.assertIn("Avancé a 40%", self._udp_cmd("ADELANTE 40", expected_substr="Avancé a 40%"))
        finally:
            cam.close()

    def test_auto_three_waypoints_mission(self):
        cam = self._connect_cam()
        try:
            self._send_cam_pose(cam, 0.15, 0.15, 0.0, detected=True)
            time.sleep(0.12)

            # Sintaxis inválida (impar y >3 waypoints)
            bad_odd = self._udp_cmd("AUTO 0.40 0.20 0.70", expected_substr="[ERROR]")
            self.assertIn("Sintaxis invalida", bad_odd)
            bad_four = self._udp_cmd("AUTO 0.2 0.2 0.4 0.2 0.6 0.2 0.8 0.2", expected_substr="[ERROR]")
            self.assertIn("Sintaxis invalida", bad_four)

            # Misión válida de 3 waypoints
            self.ctrl.sent_opcodes.clear()
            reply = self._udp_cmd("AUTO 0.40 0.20 0.70 0.40 0.90 0.20", expected_substr="multi-waypoint")
            self.assertIn("3 metas", reply)
            self.assertEqual(self.server.navigator.current_target, (0.40, 0.20))

            # Alcanzar WP1 -> cambia al WP2 sin detener la misión
            self._send_cam_pose(cam, 0.40, 0.20, 0.0, detected=True)
            deadline = time.monotonic() + 2.0
            while self.server.navigator.current_target == (0.40, 0.20) and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertTrue(self.server.navigator.is_running)
            self.assertEqual(self.server.navigator.current_target, (0.70, 0.40))

            # Alcanzar WP2 -> cambia al WP3 sin detener la misión
            self._send_cam_pose(cam, 0.70, 0.40, 0.0, detected=True)
            deadline = time.monotonic() + 2.0
            while self.server.navigator.current_target == (0.70, 0.40) and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertTrue(self.server.navigator.is_running)
            self.assertEqual(self.server.navigator.current_target, (0.90, 0.20))

            # Alcanzar WP3 -> termina misión y envía X
            self._send_cam_pose(cam, 0.91, 0.20, 0.0, detected=True)
            deadline = time.monotonic() + 2.0
            while self.server.navigator.is_running and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertFalse(self.server.navigator.is_running)
            self.assertEqual(self.ctrl.sent_opcodes[-1], "X")
        finally:
            cam.close()


class TestClientModeToggle(unittest.TestCase):
    """Verifica alternancia MANU/AUTO/ALTO y captura de hasta 3 waypoints en RoverControlClient."""

    def test_client_cli_mode_switching(self):
        client = RoverControlClient(server_ip="127.0.0.1", server_port=2222, spawn_monitor=False)
        sent: list[str] = []
        client.send_command = sent.append  # type: ignore[method-assign]
        try:
            self.assertEqual(client._nav_mode, "MANU")
            self.assertTrue(client._process_cli_entry("ADELANTE 50"))
            self.assertEqual(client._nav_mode, "MANU")

            self.assertTrue(client._process_cli_entry("AUTO 1.20 0.80"))
            self.assertEqual(client._nav_mode, "AUTO")

            # AUTO interactivo con 1 waypoint (Enter vacío en waypoint 2)
            with mock.patch("builtins.input", side_effect=["1.50", "0.60", ""]):
                self.assertTrue(client._process_cli_entry("AUTO"))
            self.assertEqual(sent[-1], "AUTO 1.500 0.600")

            # AUTO interactivo con 3 waypoints
            with mock.patch("builtins.input", side_effect=["0.30", "0.20", "0.60", "0.50", "0.90", "0.20"]):
                self.assertTrue(client._process_cli_entry("AUTO"))
            self.assertEqual(sent[-1], "AUTO 0.300 0.200 0.600 0.500 0.900 0.200")

            # AUTO inline con 3 waypoints
            self.assertTrue(client._process_cli_entry("AUTO 0.30 0.20 0.60 0.50 0.90 0.20"))
            self.assertEqual(sent[-1], "AUTO 0.30 0.20 0.60 0.50 0.90 0.20")

            # AUTO interactivo vacío solo activa modo AUTO
            with mock.patch("builtins.input", side_effect=[""]):
                self.assertTrue(client._process_cli_entry("AUTO"))
            self.assertEqual(sent[-1], "AUTO")

            self.assertTrue(client._process_cli_entry("MANU"))
            self.assertEqual(client._nav_mode, "MANU")

            self.assertTrue(client._process_cli_entry("AUTO 1.0 1.0"))
            self.assertTrue(client._process_cli_entry("ALTO"))
            self.assertEqual(client._nav_mode, "MANU")
            self.assertFalse(client._process_cli_entry("SALIR"))
        finally:
            client.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
