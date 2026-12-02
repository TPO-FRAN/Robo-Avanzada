#!/usr/bin/env python3
"""
raspberry/navigation.py — Planificador A* en Cuadrícula Métrica y Navegador Autónomo (Entrega Final).

Descripción general de funcionamiento:
  1. Conversión de pose aérea (`CamaraBueno.py` / ArUco DICT_6X6_50 ID=42):
     - La cámara reporta `(x, y)` en metros con origen `(0, 0)` en la esquina inferior izquierda,
       y `rotacion` en grados usando coordenadas de imagen (`+Y` hacia abajo -> sentido horario positivo).
     - `camera_rot_to_cart_deg()` invierte el signo (`-rotacion + ARUCO_YAW_OFFSET_DEG`) para trabajar
       en un marco cartesiano estándar antihorario (`+X` derecha, `+Y` arriba).
  2. Planificación global (`AStarPlanner`):
     - Reemplaza Dijkstra por A* (`f = g + h`) sobre una cuadrícula métrica configurable
       (`width_m`, `height_m`, `cell_size_m`, `obstacles`), usando heurística Octile (8 direcciones,
       sin *corner-cutting* diagonal) o Manhattan (4 direcciones), y simplifica nodos colineales.
  3. Seguimiento en lazo cerrado (`AutonomousNavigator`):
     - Ejecuta un hilo dedicado a 10 Hz que lee la pose más reciente desde `server.py`, sigue cada
       waypoint con control diferencial (`W <l> <r>`) vía `control.py`, se detiene (`X`) al entrar
       en el radio objetivo (`<= 0.05 m`), ante pérdida del marcador ArUco (`> 0.5 s`), o ante
       cambio a `MANU` / `ALTO`, y pausa/replanifica ante eventos ultrasónicos `OBS` -> `CLR`.
"""
import heapq
import math
import threading
import time
from typing import Any, Callable

# ── Constantes de Calibración y Configuración de Navegación ──────────────────
ESCALA_M_PX = 0.00086

DEFAULT_GRID_WIDTH_M  = 2.00   # Ancho configurable del área de trabajo (metros)
DEFAULT_GRID_HEIGHT_M = 1.50   # Alto configurable del área de trabajo (metros)
DEFAULT_CELL_SIZE_M   = 0.20   # Tamaño de cada celda cuadrada (metros)

# Lista configurable de obstáculos en coordenadas de celda (fila, columna),
# donde (0, 0) corresponde a la esquina inferior izquierda en el plano métrico.
DEFAULT_OBSTACLES: list[tuple[int, int]] = []

ARUCO_YAW_OFFSET_DEG = 0.0     # Ajuste de montaje del marcador ArUco respecto al frente del rover
GOAL_TOLERANCE_M      = 0.05    # Radio de llegada a la meta (5 cm)
GOAL_SLOWDOWN_M       = 0.35    # Distancia a partir de la cual se reduce el avance
MAX_MISSION_WAYPOINTS = 3
WAYPOINT_TOLERANCE_M  = 0.15    # Radio para avanzar al siguiente waypoint intermedio
POSE_TIMEOUT_S        = 0.50    # Tiempo máximo sin detección válida antes de frenar
CONTROL_HZ            = 10.0    # Frecuencia del lazo de control visual autónomo


# ── Funciones Auxiliares de Geometría y Ángulos ──────────────────────────────
def clamp(value: float, low: float, high: float) -> float:
    """Acota un valor numérico al intervalo cerrado [low, high]."""
    return max(low, min(high, value))


def normalize_angle_deg(angle_deg: float) -> float:
    """Normaliza un ángulo en grados al rango [-180.0, 180.0)."""
    return ((angle_deg + 180.0) % 360.0) - 180.0


def camera_rot_to_cart_deg(
    rotacion_deg: float,
    yaw_offset_deg: float = ARUCO_YAW_OFFSET_DEG,
) -> float:
    """
    Convierte `rotacion` de CamaraBueno.py (coordenadas de imagen con +Y hacia abajo,
    sentido horario positivo) al rumbo cartesiano antihorario estándar (+X=0°, +Y=+90°).
    """
    return normalize_angle_deg(-float(rotacion_deg) + float(yaw_offset_deg))


class AStarPlanner:
    """
    Planificador de rutas óptimas mediante el algoritmo A* sobre una cuadrícula métrica
    configurable. Soporta conectividad de 8 direcciones (Octile) o 4 direcciones (Manhattan).
    """

    def __init__(
        self,
        width_m: float = DEFAULT_GRID_WIDTH_M,
        height_m: float = DEFAULT_GRID_HEIGHT_M,
        cell_size_m: float = DEFAULT_CELL_SIZE_M,
        obstacles: list[tuple[int, int]] | set[tuple[int, int]] | None = None,
        use_diagonals: bool = True,
        turn_penalty: float = 0.15,
    ):
        """Inicializa dimensiones métricas, matriz de obstáculos y parámetros de movimiento."""
        if width_m <= 0 or height_m <= 0 or cell_size_m <= 0:
            raise ValueError("Las dimensiones de la cuadrícula y cell_size_m deben ser mayores a 0.")

        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.cell_size_m = float(cell_size_m)
        self.use_diagonals = bool(use_diagonals)
        self.turn_penalty = max(0.0, float(turn_penalty))

        self.num_cols = max(1, int(math.ceil(self.width_m / self.cell_size_m)))
        self.num_rows = max(1, int(math.ceil(self.height_m / self.cell_size_m)))

        self.straight_cost = 1.0
        self.diagonal_cost = math.sqrt(2.0)

        self.obstacle_matrix: list[list[bool]] = [
            [False for _ in range(self.num_cols)] for _ in range(self.num_rows)
        ]
        self.set_obstacles(obstacles if obstacles is not None else DEFAULT_OBSTACLES)

    def set_obstacles(self, obstacles: list[tuple[int, int]] | set[tuple[int, int]]):
        """Reemplaza el conjunto de celdas ocupadas `(row, col)` dentro de la cuadrícula."""
        for r in range(self.num_rows):
            for c in range(self.num_cols):
                self.obstacle_matrix[r][c] = False
        for row, col in obstacles:
            if 0 <= row < self.num_rows and 0 <= col < self.num_cols:
                self.obstacle_matrix[row][col] = True

    def is_valid_cell(self, row: int, col: int) -> bool:
        """Verifica si la celda está dentro de los límites y libre de obstáculos."""
        if row < 0 or row >= self.num_rows or col < 0 or col >= self.num_cols:
            return False
        return not self.obstacle_matrix[row][col]

    def meters_to_cell(self, x_m: float, y_m: float) -> tuple[int, int]:
        """Convierte coordenadas métricas `(x_m, y_m)` a índices de celda `(row, col)` acotados."""
        col = int(math.floor(float(x_m) / self.cell_size_m))
        row = int(math.floor(float(y_m) / self.cell_size_m))
        row = max(0, min(self.num_rows - 1, row))
        col = max(0, min(self.num_cols - 1, col))
        return (row, col)

    def cell_to_meters(self, row: int, col: int) -> tuple[float, float]:
        """Convierte una celda `(row, col)` al punto central en metros `(x_m, y_m)`."""
        x_m = (col + 0.5) * self.cell_size_m
        y_m = (row + 0.5) * self.cell_size_m
        return (round(x_m, 4), round(y_m, 4))

    def _heuristic(self, a: tuple[int, int], b: tuple[int, int]) -> float:
        """Calcula heurística admisible Octile (8-dir) o Manhattan (4-dir)."""
        dr = abs(a[0] - b[0])
        dc = abs(a[1] - b[1])
        if self.use_diagonals:
            return (dr + dc) + (self.diagonal_cost - 2.0) * min(dr, dc)
        return float(dr + dc)

    def _neighbors(self, row: int, col: int) -> list[tuple[tuple[int, int], float]]:
        """Genera vecinos transitables evitando *corner-cutting* en desplazamientos diagonales."""
        out: list[tuple[tuple[int, int], float]] = []
        straight_dirs = ((-1, 0), (1, 0), (0, -1), (0, 1))
        for dr, dc in straight_dirs:
            nr, nc = row + dr, col + dc
            if self.is_valid_cell(nr, nc):
                out.append(((nr, nc), self.straight_cost))

        if self.use_diagonals:
            diag_dirs = ((-1, -1), (-1, 1), (1, -1), (1, 1))
            for dr, dc in diag_dirs:
                nr, nc = row + dr, col + dc
                # Exigir ambas celdas ortogonales libres para evitar rozar esquinas de obstáculos
                if (
                    self.is_valid_cell(nr, nc)
                    and self.is_valid_cell(row + dr, col)
                    and self.is_valid_cell(row, col + dc)
                ):
                    out.append(((nr, nc), self.diagonal_cost))
        return out

    def find_path(
        self,
        start_cell: tuple[int, int],
        goal_cell: tuple[int, int],
    ) -> dict[str, Any]:
        """Ejecuta búsqueda A* entre `start_cell` y `goal_cell` y retorna ruta y métricas."""
        if not self.is_valid_cell(*start_cell):
            return {
                "success": False,
                "reason": f"Celda de inicio {start_cell} fuera de rango u obstáculo.",
                "path": [],
                "nodesExplored": 0,
            }
        if not self.is_valid_cell(*goal_cell):
            return {
                "success": False,
                "reason": f"Celda objetivo {goal_cell} fuera de rango u obstáculo.",
                "path": [],
                "nodesExplored": 0,
            }

        t0 = time.monotonic()
        tie = 0
        pq: list[tuple[float, int, tuple[int, int]]] = [
            (self._heuristic(start_cell, goal_cell), tie, start_cell)
        ]
        g_score: dict[tuple[int, int], float] = {start_cell: 0.0}
        parents: dict[tuple[int, int], tuple[int, int] | None] = {start_cell: None}
        closed: set[tuple[int, int]] = set()

        while pq:
            _, _, current = heapq.heappop(pq)
            if current in closed:
                continue
            closed.add(current)

            if current == goal_cell:
                path: list[tuple[int, int]] = []
                node: tuple[int, int] | None = goal_cell
                while node is not None:
                    path.append(node)
                    node = parents.get(node)
                path.reverse()
                elapsed_ms = (time.monotonic() - t0) * 1000.0
                return {
                    "success": True,
                    "path": path,
                    "cost": g_score[goal_cell] * self.cell_size_m,
                    "gridCost": g_score[goal_cell],
                    "pathLength": len(path),
                    "nodesExplored": len(closed),
                    "timeMs": elapsed_ms,
                    "start": start_cell,
                    "goal": goal_cell,
                }

            cur_g = g_score[current]
            parent = parents.get(current)
            prev_dir = (
                (current[0] - parent[0], current[1] - parent[1])
                if parent is not None
                else None
            )
            for neighbor, step_cost in self._neighbors(*current):
                if neighbor in closed:
                    continue
                step_dir = (neighbor[0] - current[0], neighbor[1] - current[1])
                turn_cost = (
                    self.turn_penalty
                    if prev_dir is not None and step_dir != prev_dir
                    else 0.0
                )
                tentative_g = cur_g + step_cost + turn_cost
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    g_score[neighbor] = tentative_g
                    parents[neighbor] = current
                    f_score = tentative_g + self._heuristic(neighbor, goal_cell)
                    tie += 1
                    heapq.heappush(pq, (f_score, tie, neighbor))

        return {
            "success": False,
            "reason": f"No existe ruta libre entre {start_cell} y {goal_cell}.",
            "path": [],
            "nodesExplored": len(closed),
        }

    @staticmethod
    def simplify_cell_path(path: list[tuple[int, int]]) -> list[tuple[int, int]]:
        """Elimina nodos intermedios colineales manteniendo solo puntos de quiebre y destino."""
        if len(path) <= 2:
            return list(path)
        simplified = [path[0]]
        for i in range(1, len(path) - 1):
            prev_r, prev_c = path[i - 1]
            cur_r, cur_c = path[i]
            next_r, next_c = path[i + 1]
            d1 = (cur_r - prev_r, cur_c - prev_c)
            d2 = (next_r - cur_r, next_c - cur_c)
            if d1 != d2:
                simplified.append((cur_r, cur_c))
        simplified.append(path[-1])
        return simplified

    def _has_line_of_sight(self, a: tuple[int, int], b: tuple[int, int]) -> bool:
        """Verifica si la línea recta en celdas entre `a` y `b` está libre de obstáculos."""
        r0, c0 = a
        r1, c1 = b
        dr = r1 - r0
        dc = c1 - c0
        steps = max(1, max(abs(dr), abs(dc)) * 4)
        for i in range(steps + 1):
            t = i / steps
            r = int(round(r0 + dr * t))
            c = int(round(c0 + dc * t))
            if not self.is_valid_cell(r, c):
                return False
        return True

    def smooth_cell_path(self, path: list[tuple[int, int]]) -> list[tuple[int, int]]:
        """Aplica string-pulling con línea de vista para eliminar giros innecesarios."""
        if len(path) <= 2:
            return list(path)
        smoothed = [path[0]]
        anchor_idx = 0
        while anchor_idx < len(path) - 1:
            next_idx = len(path) - 1
            while next_idx > anchor_idx + 1:
                if self._has_line_of_sight(path[anchor_idx], path[next_idx]):
                    break
                next_idx -= 1
            smoothed.append(path[next_idx])
            anchor_idx = next_idx
        return smoothed

    def plan_meters(
        self,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
    ) -> dict[str, Any]:
        """
        Planifica con A* en coordenadas métricas (metros) y retorna lista de waypoints `(x, y)`.
        El último waypoint se ajusta exactamente a `(goal_x, goal_y)`.
        """
        start_cell = self.meters_to_cell(start_x, start_y)
        goal_cell = self.meters_to_cell(goal_x, goal_y)
        res = self.find_path(start_cell, goal_cell)
        if not res["success"]:
            res["waypoints"] = []
            return res

        simplified_cells = self.smooth_cell_path(self.simplify_cell_path(res["path"]))
        waypoints = [self.cell_to_meters(r, c) for r, c in simplified_cells]

        # Evitar retroceso al centro de la celda inicial si hay más waypoints adelante
        if len(waypoints) > 1:
            waypoints = waypoints[1:]

        waypoints[-1] = (round(float(goal_x), 3), round(float(goal_y), 3))
        res["waypoints"] = waypoints
        return res


class AutonomousNavigator:
    """
    Controlador de navegación autónoma en lazo cerrado (Hilo 4 en Raspberry Pi 5).
    Consume pose desde cámara aérea (`CamaraBueno.py` vía `server.py`), planifica ruta con
    `AStarPlanner` y envía velocidades diferenciales `W <l> <r>` a `RoverController`.
    """

    def __init__(
        self,
        controller: Any,
        pose_provider: Callable[[], dict[str, Any]],
        notify_callback: Callable[[str], None] | None = None,
        planner: AStarPlanner | None = None,
        goal_tolerance_m: float = GOAL_TOLERANCE_M,
        waypoint_tolerance_m: float = WAYPOINT_TOLERANCE_M,
        pose_timeout_s: float = POSE_TIMEOUT_S,
        control_hz: float = CONTROL_HZ,
    ):
        """Configura dependencias de hardware, proveedor de pose aérea y planificador A*."""
        self.controller = controller
        self.pose_provider = pose_provider
        self.notify_callback = notify_callback
        self.planner = planner if planner is not None else AStarPlanner()

        self.goal_tolerance_m = float(goal_tolerance_m)
        self.waypoint_tolerance_m = float(waypoint_tolerance_m)
        self.pose_timeout_s = float(pose_timeout_s)
        self.control_period_s = 1.0 / max(1.0, float(control_hz))

        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._running = False
        self._target: tuple[float, float] | None = None
        self._goals: list[tuple[float, float]] = []

        self._obs_paused = False
        self._replan_requested = False

    @property
    def is_running(self) -> bool:
        """Indica si existe una misión autónoma ejecutándose actualmente."""
        with self._lock:
            return self._running

    @property
    def current_target(self) -> tuple[float, float] | None:
        """Retorna el objetivo `(x, y)` en metros de la misión activa, si existe."""
        with self._lock:
            return self._target

    @property
    def current_goals(self) -> list[tuple[float, float]]:
        """Retorna la lista de metas `(x, y)` de la misión activa."""
        with self._lock:
            return list(self._goals)

    def _notify(self, message: str):
        """Envía notificaciones de progreso o estado hacia la terminal de respuestas."""
        print(f"[AUTO] {message}")
        if self.notify_callback is not None:
            self.notify_callback(message)

    def on_hardware_event(self, tag: str, parts: list[str]):
        """
        Hook invocado por `control.py` ante eventos asíncronos de la ESP32 (`OBS`, `CLR`, `TD`)
        para pausar comandos `W` mientras dura la evasión ultrasónica y replanificar al librar.
        """
        del parts
        with self._lock:
            if not self._running:
                return
            if tag == "OBS":
                self._obs_paused = True
            elif tag == "CLR":
                self._obs_paused = False
                self._replan_requested = True

    def start_mission(self, target_x: float, target_y: float) -> str:
        """
        Inicia (o reemplaza) una misión autónoma hacia `(target_x, target_y)` en metros.
        Verifica la pose actual, calcula la ruta inicial con A* y arranca el hilo de control.
        """
        return self.start_mission_waypoints([(target_x, target_y)])

    def start_mission_waypoints(self, goals: list[tuple[float, float]]) -> str:
        """
        Inicia (o reemplaza) una misión autónoma secuencial de 1 a `MAX_MISSION_WAYPOINTS` metas.
        Verifica la pose actual y rutas A* antes de arrancar el hilo de control.
        """
        self.cancel()

        if not goals or len(goals) > MAX_MISSION_WAYPOINTS:
            return f"[AUTO ERROR] Debe indicar entre 1 y {MAX_MISSION_WAYPOINTS} waypoints."

        clean_goals: list[tuple[float, float]] = []
        for gx, gy in goals:
            fgx, fgy = float(gx), float(gy)
            if not (math.isfinite(fgx) and math.isfinite(fgy)):
                return "[AUTO ERROR] La meta debe contener coordenadas finitas."
            clean_goals.append((fgx, fgy))

        pose = self.pose_provider()
        if not pose.get("connected", False):
            return "[AUTO] Esperando conexión de cámara aérea (CamaraBueno.py en TCP:6000) antes de mover."
        if not pose.get("detected", False) or pose.get("age_s", 999.0) > self.pose_timeout_s:
            return "[AUTO] Marcador ArUco ID 42 no detectado aún; esperando señal válida para planificar A*."

        start = (pose["x"], pose["y"])
        first_waypoints: list[tuple[float, float]] = []
        total_nodes = 0
        leg_start = start
        for idx, (gx, gy) in enumerate(clean_goals):
            plan = self.planner.plan_meters(leg_start[0], leg_start[1], gx, gy)
            if not plan["success"]:
                return f"[AUTO ERROR] {plan['reason']}"
            total_nodes += int(plan["nodesExplored"])
            if idx == 0:
                first_waypoints = plan["waypoints"]
            leg_start = (gx, gy)

        with self._lock:
            self._goals = list(clean_goals)
            self._target = clean_goals[0]
            self._obs_paused = False
            self._replan_requested = False
            self._cancel_event.clear()
            self._running = True
            self._thread = threading.Thread(
                target=self._navigation_loop,
                args=(list(clean_goals), first_waypoints),
                daemon=True,
                name="AutonomousNavigator",
            )
            self._thread.start()

        if len(clean_goals) == 1:
            tx, ty = clean_goals[0]
            return (
                f"[AUTO] Ruta A* calculada ({len(first_waypoints)} waypoint(s), "
                f"nodos explorados={total_nodes}) -> Meta X={tx:.2f}m, Y={ty:.2f}m"
            )
        metas_str = " -> ".join(f"({gx:.2f},{gy:.2f})" for gx, gy in clean_goals)
        return (
            f"[AUTO] Ruta A* multi-waypoint calculada ({len(clean_goals)} metas, "
            f"tramo 1={len(first_waypoints)} waypoint(s), nodos explorados={total_nodes}) -> {metas_str}"
        )

    def cancel(self, stop_rover: bool = True):
        """Detiene de forma determinista el hilo autónomo activo y opcionalmente frena el rover."""
        thread_to_join: threading.Thread | None = None
        with self._lock:
            if self._running or (self._thread is not None and self._thread.is_alive()):
                self._cancel_event.set()
                thread_to_join = self._thread
        if thread_to_join is not None and thread_to_join is not threading.current_thread():
            thread_to_join.join(timeout=1.5)
        with self._lock:
            self._running = False
            self._obs_paused = False
            self._replan_requested = False
            self._target = None
            self._goals = []
            self._thread = None
        if stop_rover:
            try:
                self.controller.emergency_stop()
            except Exception:
                pass

    @staticmethod
    def compute_wheel_speeds(
        x_m: float,
        y_m: float,
        rotacion_deg: float,
        wp_x: float,
        wp_y: float,
        dist_goal_m: float,
    ) -> tuple[int, int]:
        """
        Calcula velocidades diferenciales `(left_pct, right_pct)` para alinear el rover
        hacia el waypoint `(wp_x, wp_y)` usando la pose aérea del marcador ArUco.
        """
        theta_cart = camera_rot_to_cart_deg(rotacion_deg)
        target_deg = math.degrees(math.atan2(wp_y - y_m, wp_x - x_m))
        err_deg = normalize_angle_deg(target_deg - theta_cart)

        # Error angular grande: giro diferencial en sitio antes de avanzar
        if abs(err_deg) > 25.0:
            turn_spd = int(round(clamp(1.0 * abs(err_deg), 60.0, 75.0)))
            if err_deg > 0.0:
                # Objetivo a la izquierda (CCW): rueda izq atrás, der adelante
                return (-turn_spd, turn_spd)
            # Objetivo a la derecha (CW): rueda izq adelante, der atrás
            return (turn_spd, -turn_spd)

        # Reducir avance y corrección de rumbo juntos al acercarse a la meta.
        factor = clamp(dist_goal_m / GOAL_SLOWDOWN_M, 0.0, 1.0)
        base_spd = 60.0 + 20.0 * factor           # 60% cerca .. 80% lejos
        diff = 0.8 * err_deg * (base_spd / 80.0)
        left_pct = round(clamp(base_spd - diff, 50.0, 100.0))
        right_pct = round(clamp(base_spd + diff, 50.0, 100.0))
        return (left_pct, right_pct)

    def _navigation_loop(
        self,
        goals: list[tuple[float, float]],
        waypoints: list[tuple[float, float]],
    ):
        """Bucle de control visual a 10 Hz que ejecuta la ruta A* secuencialmente hasta la meta final."""
        goal_idx = 0
        target_x, target_y = goals[goal_idx]
        wp_idx = 0
        last_cmd: tuple[int, int] | None = None
        last_cmd_ts = 0.0
        lost_notified = False
        stopped_for_loss = False

        try:
            while not self._cancel_event.is_set():
                loop_start = time.monotonic()
                pose = self.pose_provider()

                pose_valid = (
                    pose.get("connected", False)
                    and pose.get("detected", False)
                    and pose.get("age_s", 999.0) <= self.pose_timeout_s
                )
                if not pose_valid:
                    if not stopped_for_loss:
                        self.controller.emergency_stop()
                        last_cmd = (0, 0)
                        stopped_for_loss = True
                    if not lost_notified:
                        self._notify("Seguridad AUTO: señal de cámara/ArUco perdida; rover detenido esperando detección.")
                        lost_notified = True
                    self._cancel_event.wait(self.control_period_s)
                    continue

                if lost_notified:
                    self._notify("Señal ArUco recuperada; reanudando navegación A*.")
                    lost_notified = False
                stopped_for_loss = False

                with self._lock:
                    obs_paused = self._obs_paused
                    need_replan = self._replan_requested
                    if need_replan:
                        self._replan_requested = False

                if obs_paused:
                    # Respetar retroceso automático M_REV de la ESP32 sin pisarlo con W
                    last_cmd = None
                    self._cancel_event.wait(self.control_period_s)
                    continue

                x_m = float(pose["x"])
                y_m = float(pose["y"])
                rot_deg = float(pose["rotacion"])

                if need_replan:
                    replan = self.planner.plan_meters(x_m, y_m, target_x, target_y)
                    if not replan["success"] or not replan["waypoints"]:
                        self.controller.emergency_stop()
                        self._notify(f"Replanificación A* fallida: {replan.get('reason', 'sin ruta')}. Rover detenido.")
                        break
                    waypoints = replan["waypoints"]
                    wp_idx = 0
                    self._notify(f"Ruta A* replanificada tras evasión ({len(waypoints)} waypoint(s)).")

                dist_goal = math.hypot(target_x - x_m, target_y - y_m)
                if dist_goal <= self.goal_tolerance_m:
                    if goal_idx < len(goals) - 1:
                        self._notify(
                            f"Waypoint {goal_idx + 1}/{len(goals)} alcanzado (r <= {self.goal_tolerance_m:.2f}m): "
                            f"X={x_m:.2f}m, Y={y_m:.2f}m. Avanzando al siguiente..."
                        )
                        goal_idx += 1
                        target_x, target_y = goals[goal_idx]
                        with self._lock:
                            self._target = (target_x, target_y)
                        replan = self.planner.plan_meters(x_m, y_m, target_x, target_y)
                        if not replan["success"] or not replan["waypoints"]:
                            self.controller.emergency_stop()
                            self._notify(f"Replanificación A* fallida: {replan.get('reason', 'sin ruta')}. Rover detenido.")
                            break
                        waypoints = replan["waypoints"]
                        wp_idx = 0
                        last_cmd = None
                        dist_goal = math.hypot(target_x - x_m, target_y - y_m)
                        self._notify(
                            f"Tramo {goal_idx + 1}/{len(goals)} planificado ({len(waypoints)} waypoint(s)) "
                            f"-> X={target_x:.2f}m, Y={target_y:.2f}m."
                        )
                    else:
                        self.controller.emergency_stop()
                        self._notify(
                            f"Meta alcanzada (r <= {self.goal_tolerance_m:.2f}m): "
                            f"X={x_m:.2f}m, Y={y_m:.2f}m (dist={dist_goal:.2f}m)."
                        )
                        break

                # Avanzar los puntos intermedios al entrar en su radio de paso.
                while wp_idx < len(waypoints) - 1:
                    wx, wy = waypoints[wp_idx]
                    if math.hypot(wx - x_m, wy - y_m) > self.waypoint_tolerance_m:
                        break
                    wp_idx += 1
                wx, wy = waypoints[wp_idx]

                left_pct, right_pct = self.compute_wheel_speeds(
                    x_m, y_m, rot_deg, wx, wy, dist_goal
                )

                now = time.monotonic()
                if (left_pct, right_pct) != last_cmd or (now - last_cmd_ts) >= 0.30:
                    self.controller.set_wheel_speeds(left_pct, right_pct)
                    last_cmd = (left_pct, right_pct)
                    last_cmd_ts = now

                elapsed = time.monotonic() - loop_start
                sleep_s = self.control_period_s - elapsed
                if sleep_s > 0:
                    self._cancel_event.wait(sleep_s)
        finally:
            with self._lock:
                self._running = False
                self._obs_paused = False
                self._replan_requested = False
                self._target = None
                self._goals = []
