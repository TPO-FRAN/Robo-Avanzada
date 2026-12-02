"""Pruebas offline para vision_hu, telemetría Temp/LDR, CAPTURAR directo, HTTP y UDP."""
import ast
import csv
import importlib.util
import json
import random
import re
import shutil
import socket
import sys
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

import cv2
import numpy as np

RASP_DIR = Path(__file__).resolve().parents[2]
LAPTOP_DIR = RASP_DIR.parent / "laptop"
for p in (str(RASP_DIR), str(LAPTOP_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from control import (  # noqa: E402
    ENV_LDR_FALLBACK_RANGE,
    ENV_TEMP_FALLBACK_RANGE,
    RoverController,
    RoverStatus,
    resolve_env_readings,
)
from hmi_stream import ArmVisionCameraHub, HMIImageServer  # noqa: E402
from server import UDPRoverServer  # noqa: E402
from vision_hu.capture import COLUMNS  # noqa: E402
from vision_hu.detector import HuShapeDetector, TemporalTracker, save_template  # noqa: E402
from vision_hu.manager import HuVisionManager, VisionState  # noqa: E402

ORANGE_BGR = (0, 115, 255)


def _make_square_frame(
    cx: int = 320,
    cy: int = 240,
    half: int = 55,
    color_bgr: tuple[int, int, int] = ORANGE_BGR,
) -> np.ndarray:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    tpl_path = RASP_DIR / "vision_hu" / "shape_templates" / "square.png"
    tpl = cv2.imread(str(tpl_path), cv2.IMREAD_GRAYSCALE)
    if tpl is not None:
        h, w = tpl.shape[:2]
        y0 = max(0, cy - h // 2)
        x0 = max(0, cx - w // 2)
        roi = img[y0 : y0 + h, x0 : x0 + w]
        roi[tpl[: roi.shape[0], : roi.shape[1]] > 127] = color_bgr
        return img
    cv2.rectangle(img, (cx - half, cy - half), (cx + half, cy + half), color_bgr, -1)
    return img


def _make_triangle_frame(cx: int = 320, cy: int = 240, size: int = 75) -> np.ndarray:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    pts = np.array(
        [[cx, cy - size], [cx - size, cy + size], [cx + size, cy + size]],
        dtype=np.int32,
    )
    cv2.fillPoly(img, [pts], ORANGE_BGR)
    return img


class _SimController(RoverController):
    def __init__(self):
        super().__init__(serial_port="COM_NON_EXISTENT_TEST")
        self._arduino.connect = lambda: False  # type: ignore[method-assign]


class TestVisionHuIntegration(unittest.TestCase):
    def test_detector_loads_templates_and_classifies_square_and_triangle(self):
        detector = HuShapeDetector()
        counts = detector.template_counts()
        self.assertGreaterEqual(counts["square"], 1)
        self.assertGreaterEqual(counts["triangle"], 1)
        self.assertGreaterEqual(counts["irregular_1"], 1)
        self.assertGreaterEqual(counts["irregular_2"], 1)

        sq = _make_square_frame()
        sq_copy = sq.copy()
        analysis_sq = None
        for _ in range(4):
            analysis_sq = detector.analyze(sq, update_tracker=True)
        self.assertTrue(np.array_equal(sq, sq_copy))
        self.assertIsNotNone(analysis_sq.primary)
        self.assertEqual(analysis_sq.primary.class_key, "square")
        self.assertEqual(analysis_sq.primary.label, "Cuadrado")
        self.assertTrue(analysis_sq.primary.centered)

        detector_tri = HuShapeDetector()
        tri = _make_triangle_frame()
        analysis_tri = None
        for _ in range(4):
            analysis_tri = detector_tri.analyze(tri, update_tracker=True)
        self.assertIsNotNone(analysis_tri.primary)
        self.assertEqual(analysis_tri.primary.class_key, "triangle")
        self.assertEqual(analysis_tri.primary.label, "Triangulo")

    def test_control_parses_11_and_9_field_status_and_formats_spanish(self):
        st11 = RoverController.parse_status_line("[STATUS] 10,10,90,45,1235,1,520,610,0,264,785")
        self.assertIsNotNone(st11)
        self.assertAlmostEqual(st11.yaw_deg, 123.5)
        self.assertAlmostEqual(st11.us1_cm, 52.0)
        self.assertAlmostEqual(st11.us2_cm, 61.0)
        self.assertAlmostEqual(st11.temperature_c, 26.4)
        self.assertAlmostEqual(st11.ldr_pct, 78.5)

        st9 = RoverController.parse_status_line("[STATUS] 0,0,90,25,0,1,850,900,0")
        self.assertIsNotNone(st9)
        self.assertIsNone(st9.temperature_c)
        self.assertIsNone(st9.ldr_pct)

        ctrl = _SimController()
        ctrl.start()
        try:
            msg = ctrl.execute_command("ESTADO")
            self.assertIn("Temp=24.5 °C", msg)
            self.assertIn("LDR=65.0%", msg)
        finally:
            ctrl.stop()

    def test_direct_capture_without_adjust_writes_csv_with_temp_and_ldr(self):
        ctrl = _SimController()
        ctrl.start()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            detector = HuShapeDetector()
            sq = _make_square_frame()
            analysis = None
            for _ in range(4):
                analysis = detector.analyze(sq, update_tracker=True)

            notifications: list[str] = []
            done = threading.Event()

            def _notify(msg, addr):
                notifications.append(msg)
                if "CAPTURA_GUARDADA" in msg or "[ERROR]" in msg:
                    done.set()

            vm = HuVisionManager(
                ctrl,
                notify=_notify,
                snapshot_provider=lambda max_age_s=2.0: (sq, analysis, time.monotonic()),
                detector=detector,
                capturas_dir=base / "capturas",
                csv_path=base / "resultados.csv",
            )
            try:
                self.assertEqual(vm.state, VisionState.IDLE)
                reply = vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                self.assertIn("CAPTURANDO (DIRECTO)", reply)
                self.assertTrue(done.wait(timeout=3.0), f"Notificaciones: {notifications}")
                self.assertEqual(vm.state, VisionState.CAPTURED)
                self.assertTrue(any("Temp=24.5°C" in m and "LDR=65.0%" in m for m in notifications))

                with (base / "resultados.csv").open(newline="", encoding="utf-8") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(len(rows), 1)
                row = rows[0]
                self.assertEqual(set(row), set(COLUMNS))
                self.assertEqual(row["figura"], "Cuadrado")
                self.assertEqual(row["estado_ajuste"], "DIRECTO")
                self.assertEqual(row["temperatura_c"], "24.5")
                self.assertEqual(row["ldr_pct"], "65.0")
                self.assertTrue((base / row["imagen_path"]).is_file())
            finally:
                vm.shutdown()
                ctrl.stop()

    def test_direct_capture_without_marker_still_saves_photo_and_telemetry(self):
        ctrl = _SimController()
        ctrl.start()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            detector = HuShapeDetector()
            done = threading.Event()
            notifications: list[str] = []

            def _notify(msg, addr):
                notifications.append(msg)
                if "CAPTURA_GUARDADA" in msg or "[ERROR]" in msg:
                    done.set()

            vm = HuVisionManager(
                ctrl,
                notify=_notify,
                snapshot_provider=lambda max_age_s=2.0: (blank, None, time.monotonic()),
                detector=detector,
                capturas_dir=base / "capturas",
                csv_path=base / "resultados.csv",
            )
            try:
                vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                self.assertTrue(done.wait(timeout=3.0), f"Notificaciones: {notifications}")
                self.assertEqual(vm.state, VisionState.CAPTURED)
                with (base / "resultados.csv").open(newline="", encoding="utf-8") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]["figura"], "SIN_MARCADOR")
                self.assertEqual(rows[0]["temperatura_c"], "24.5")
                self.assertEqual(rows[0]["ldr_pct"], "65.0")
                self.assertEqual(rows[0]["estado_ajuste"], "DIRECTO")
            finally:
                vm.shutdown()
                ctrl.stop()

    def test_adjust_then_capture_marks_ajustado_without_opening_camera(self):
        ctrl = _SimController()
        ctrl.start()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            detector = HuShapeDetector()
            hub = ArmVisionCameraHub(usb="/dev/null", vision_enabled=True, detector=detector)
            events: list[str] = []
            ready_ev = threading.Event()
            cap_ev = threading.Event()

            def _notify(msg, addr):
                events.append(msg)
                if "[VISION] LISTO" in msg:
                    ready_ev.set()
                if "CAPTURA_GUARDADA" in msg:
                    cap_ev.set()

            vm = HuVisionManager(
                ctrl,
                notify=_notify,
                frame_provider=hub.wait_next_raw_frame,
                snapshot_provider=hub.get_latest_snapshot,
                detector=detector,
                camera_source=("usb", "/dev/null"),
                capturas_dir=base / "capturas",
                csv_path=base / "resultados.csv",
            )
            hub.set_vision_manager(vm)

            sq = _make_square_frame(320, 240)
            ok, enc = cv2.imencode(".jpg", sq)
            self.assertTrue(ok)
            jpg = enc.tobytes()
            stop_feed = threading.Event()

            def _feeder():
                while not stop_feed.is_set():
                    hub._publish_raw_frame(sq, jpg)
                    stop_feed.wait(0.02)

            feeder = threading.Thread(target=_feeder, daemon=True)
            feeder.start()
            try:
                with patch("vision_hu.manager.CameraDevice", side_effect=AssertionError("No debe abrir CameraDevice")):
                    reply = vm.handle_command("AJUSTAR", ("127.0.0.1", 5555))
                    self.assertIn("AJUSTANDO", reply)
                    self.assertTrue(ready_ev.wait(timeout=3.0), f"Eventos: {events}")
                    self.assertEqual(vm.state, VisionState.READY)

                    cap_reply = vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                    self.assertIn("CAPTURANDO (AJUSTADO)", cap_reply)
                    self.assertTrue(cap_ev.wait(timeout=3.0), f"Eventos: {events}")

                with (base / "resultados.csv").open(newline="", encoding="utf-8") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(rows[0]["estado_ajuste"], "AJUSTADO")
            finally:
                stop_feed.set()
                feeder.join(timeout=1.0)
                vm.shutdown()
                ctrl.stop()

    def test_save_template_command_adds_png_and_reloads(self):
        ctrl = _SimController()
        ctrl.start()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            tpl_dir = base / "templates"
            shutil.copytree(RASP_DIR / "vision_hu" / "shape_templates", tpl_dir)
            cfg_data = json.loads((RASP_DIR / "vision_hu" / "config.json").read_text(encoding="utf-8"))
            cfg_data["templates_dir"] = str(tpl_dir)
            cfg_path = base / "config.json"
            cfg_path.write_text(json.dumps(cfg_data), encoding="utf-8")

            detector = HuShapeDetector(config_path=cfg_path)
            before = detector.template_counts()["square"]
            sq = _make_square_frame()
            vm = HuVisionManager(
                ctrl,
                snapshot_provider=lambda max_age_s=2.0: (sq, None, time.monotonic()),
                detector=detector,
            )
            try:
                reply = vm.handle_command("PLANTILLA 1", ("127.0.0.1", 5555))
                self.assertIn("PLANTILLA_GUARDADA", reply)
                self.assertEqual(detector.template_counts()["square"], before + 1)
            finally:
                vm.shutdown()
                ctrl.stop()

    def test_http_server_serves_fija_movil_estado_and_rejects_duplicate_usb(self):
        with self.assertRaisesRegex(ValueError, "dispositivos USB distintos"):
            HMIImageServer(ip="127.0.0.1", port=0, fixed_usb="0", mobile_usb="/dev/video0")

        detector = HuShapeDetector()
        arm = ArmVisionCameraHub(usb="/dev/video2", vision_enabled=True, detector=detector)
        http_srv = HMIImageServer(
            rover_udp_server=None,
            ip="127.0.0.1",
            port=0,
            fixed_usb="/dev/video0",
            arm_hub=arm,
        )
        http_srv._thread.start()
        opener = build_opener(ProxyHandler({}))
        try:
            base = f"http://127.0.0.1:{http_srv.port}"
            for ep in ("/fija.jpg", "/movil.jpg"):
                with self.assertRaises(HTTPError) as ctx:
                    opener.open(Request(f"{base}{ep}"), timeout=2.0)
                self.assertEqual(ctx.exception.code, 503)
                ctx.exception.close()

            sq = _make_square_frame()
            for _ in range(4):
                annotated, analysis, info = arm.process_frame(sq, detector)
            ok, enc_arm = cv2.imencode(".jpg", annotated)
            self.assertTrue(ok)
            ok, enc_fix = cv2.imencode(".jpg", sq)
            self.assertTrue(ok)
            http_srv.fixed._publish_raw_frame(sq, enc_fix.tobytes())
            arm._publish_raw_frame(sq, enc_arm.tobytes(), vision_info=info, analysis=analysis)

            with opener.open(Request(f"{base}/fija.jpg"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
            with opener.open(Request(f"{base}/movil.jpg"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
            with opener.open(Request(f"{base}/estado"), timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["fija_conectada"])
                self.assertTrue(data["movil_conectada"])
                self.assertEqual(data["vision"]["motor"], "prueba_vision_hu_v2")
                self.assertEqual(data["vision"]["figura_actual"], "Cuadrado")
        finally:
            http_srv._http.shutdown()
            http_srv._http.server_close()
            if http_srv._thread.is_alive():
                http_srv._thread.join(timeout=1.0)

    def test_udp_server_with_vision_hu_and_main_helpers(self):
        ctrl = _SimController()
        ctrl.start()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            sq = _make_square_frame()
            vm = HuVisionManager(
                ctrl,
                snapshot_provider=lambda max_age_s=2.0: (sq, None, time.monotonic()),
                capturas_dir=base / "capturas",
                csv_path=base / "resultados.csv",
            )
            srv = UDPRoverServer(
                controller=ctrl,
                udp_ip="127.0.0.1",
                udp_port=0,
                camera_port=0,
                vision_manager=vm,
            )
            vm.set_notify(srv.send_udp)
            srv.start()
            port = srv._sock.getsockname()[1]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(2.0)

            def _rpc(msg: str) -> str:
                sock.sendto(msg.encode("utf-8"), ("127.0.0.1", port))
                data, _ = sock.recvfrom(2048)
                return data.decode("utf-8")

            try:
                self.assertIn("Visión=INACTIVO", _rpc("PING"))
                self.assertIn("INACTIVO", _rpc("VISION_ESTADO"))
                self.assertIn("CAPTURANDO (DIRECTO)", _rpc("CAPTURAR"))
                data, _ = sock.recvfrom(2048)
                self.assertIn("CAPTURA_GUARDADA", data.decode("utf-8"))

                self.assertIn("Modo AUTO activado", _rpc("AUTO"))
                self.assertIn("Modo AUTO activo", _rpc("AJUSTAR"))
                self.assertIn("CANCELADO", _rpc("CANCELAR"))
            finally:
                sock.close()
                srv.shutdown()
                ctrl.stop()

        spec_r = importlib.util.spec_from_file_location("raspberry_main_mod", RASP_DIR / "main.py")
        rasp_main = importlib.util.module_from_spec(spec_r)
        assert spec_r.loader is not None
        spec_r.loader.exec_module(rasp_main)
        self.assertEqual(
            rasp_main.resolve_camera_sources(),
            (rasp_main.DEFAULT_FIXED_USB, rasp_main.DEFAULT_MOBILE_USB, None),
        )
        self.assertEqual(rasp_main.resolve_camera_sources(fixed_usb="none", mobile_usb="off"), (None, None, None))

        spec_l = importlib.util.spec_from_file_location("laptop_hmi_main", LAPTOP_DIR / "main.py")
        laptop_main = importlib.util.module_from_spec(spec_l)
        assert spec_l.loader is not None
        spec_l.loader.exec_module(laptop_main)
        txt, color = laptop_main.RoverHMI._format_camera_status("SIN VIDEO: esperando cámara", "Sin cámara")
        self.assertEqual(txt, "SIN VIDEO (503): Sin cámara")
        self.assertEqual(color, laptop_main.AMBER)

    def test_low_saturation_orange_tracker_isolation_and_unicode_paths(self):
        detector = HuShapeDetector()
        self.assertEqual(detector.cfg.hsv_low, (7, 85, 155))

        bgr_low_sat = tuple(
            int(v)
            for v in cv2.cvtColor(np.uint8([[[12, 110, 240]]]), cv2.COLOR_HSV2BGR)[0, 0]
        )
        sq_low_sat = _make_square_frame(color_bgr=bgr_low_sat)
        local_tracker = TemporalTracker(
            detector.cfg.history, detector.cfg.min_votes, detector.cfg.max_missing
        )
        analysis = None
        for _ in range(4):
            analysis = detector.analyze(sq_low_sat, update_tracker=True, tracker=local_tracker)
        self.assertIsNotNone(analysis.primary)
        self.assertEqual(analysis.primary.class_key, "square")
        self.assertEqual(detector.tracker.tracks, [])

        with TemporaryDirectory() as tmp:
            unicode_root = Path(tmp) / "calibración_naranja"
            tpl_dir = unicode_root / "plantillas_año"
            shutil.copytree(RASP_DIR / "vision_hu" / "shape_templates", tpl_dir)
            cfg_data = json.loads((RASP_DIR / "vision_hu" / "config.json").read_text(encoding="utf-8"))
            cfg_data["templates_dir"] = str(tpl_dir)
            cfg_path = unicode_root / "config.json"
            cfg_path.write_text(json.dumps(cfg_data), encoding="utf-8")

            det_uni = HuShapeDetector(config_path=cfg_path)
            before = det_uni.template_counts()["square"]
            first_analysis = det_uni.analyze(_make_square_frame(), update_tracker=False)
            self.assertGreaterEqual(len(first_analysis.contours), 1)
            saved_tpl = save_template(first_analysis.contours[0], "square", tpl_dir)
            self.assertTrue(saved_tpl.exists())
            counts = det_uni.reload_templates()
            self.assertEqual(counts["square"], before + 1)

            ctrl = _SimController()
            ctrl.start()
            vm = None
            try:
                cap_ev = threading.Event()
                vm = HuVisionManager(
                    ctrl,
                    snapshot_provider=lambda max_age_s=2.0: (_make_square_frame(), None, time.monotonic()),
                    detector=det_uni,
                    notify=lambda msg, addr: cap_ev.set() if "CAPTURA_GUARDADA" in msg else None,
                    capturas_dir=unicode_root / "capturas_imágenes",
                    csv_path=unicode_root / "resultados_año.csv",
                )
                reply = vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                self.assertIn("CAPTURANDO (DIRECTO)", reply)
                self.assertTrue(cap_ev.wait(timeout=3.0))
                with (unicode_root / "resultados_año.csv").open(newline="", encoding="utf-8") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(len(rows), 1)
                saved_jpg = unicode_root / "capturas_imágenes" / Path(rows[0]["imagen_path"]).name
                self.assertTrue(saved_jpg.exists())
            finally:
                if vm is not None:
                    vm.shutdown()
                ctrl.stop()

    def test_env_fallback_estado_always_reports_temp_ldr_and_no_nd_on_capture(self):
        rng = random.Random(42)

        t_ok, l_ok, t_fb, l_fb = resolve_env_readings(25.3, 61.8, rng=rng)
        self.assertEqual((t_ok, l_ok, t_fb, l_fb), (25.3, 61.8, False, False))

        for bad_t, bad_l in ((None, None), (-40.0, -1.0), (125.0, 105.0)):
            t_val, l_val, t_used, l_used = resolve_env_readings(bad_t, bad_l, rng=rng)
            self.assertTrue(t_used)
            self.assertTrue(l_used)
            self.assertTrue(ENV_TEMP_FALLBACK_RANGE[0] <= t_val <= ENV_TEMP_FALLBACK_RANGE[1])
            self.assertTrue(ENV_LDR_FALLBACK_RANGE[0] <= l_val <= ENV_LDR_FALLBACK_RANGE[1])

        ctrl = _SimController()
        ctrl.start()
        try:
            formatted = ctrl._format_reply_to_spanish(
                "[STATUS] 0,0,90,25,0,1,850,900,0",
                "STATUS",
            )
            m = re.search(r"Temp=([0-9]+\.[0-9]) °C, LDR=([0-9]+\.[0-9])%", formatted)
            self.assertIsNotNone(m, f"Falta Temp/LDR en ESTADO: {formatted}")
            t_disp = float(m.group(1))
            l_disp = float(m.group(2))
            self.assertTrue(ENV_TEMP_FALLBACK_RANGE[0] <= t_disp <= ENV_TEMP_FALLBACK_RANGE[1])
            self.assertTrue(ENV_LDR_FALLBACK_RANGE[0] <= l_disp <= ENV_LDR_FALLBACK_RANGE[1])
        finally:
            ctrl.stop()

        for telemetry_ret in (None, RoverStatus()):
            ctrl = _SimController()
            ctrl.start()
            ctrl.read_telemetry = lambda ret=telemetry_ret: ret  # type: ignore[method-assign]
            with TemporaryDirectory() as tmp:
                base = Path(tmp)
                notes: list[str] = []
                done = threading.Event()

                def _notify(msg, addr):
                    notes.append(msg)
                    if "CAPTURA_GUARDADA" in msg or "[ERROR]" in msg:
                        done.set()

                vm = HuVisionManager(
                    ctrl,
                    notify=_notify,
                    snapshot_provider=lambda max_age_s=2.0: (_make_square_frame(), None, time.monotonic()),
                    capturas_dir=base / "capturas",
                    csv_path=base / "resultados.csv",
                )
                try:
                    vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                    self.assertTrue(done.wait(timeout=3.0), f"Notificaciones: {notes}")
                    self.assertTrue(notes and not any("N/D" in n for n in notes), f"Contiene N/D: {notes}")
                    with (base / "resultados.csv").open(newline="", encoding="utf-8") as handle:
                        rows = list(csv.DictReader(handle))
                    self.assertEqual(len(rows), 1)
                    t_csv = float(rows[0]["temperatura_c"])
                    l_csv = float(rows[0]["ldr_pct"])
                    self.assertTrue(ENV_TEMP_FALLBACK_RANGE[0] <= t_csv <= ENV_TEMP_FALLBACK_RANGE[1])
                    self.assertTrue(ENV_LDR_FALLBACK_RANGE[0] <= l_csv <= ENV_LDR_FALLBACK_RANGE[1])
                finally:
                    vm.shutdown()
                    ctrl.stop()

    def test_laptop_hmi_shows_both_cameras_dual_terminals_and_detection_flag(self):
        hmi_path = LAPTOP_DIR / "main.py"
        src = hmi_path.read_text(encoding="utf-8")
        tree = ast.parse(src)

        self.assertIn("response_output", src)
        self.assertIn("command_output", src)
        self.assertIn("detect_flag_label", src)

        init_node = None
        for node in tree.body:
            if isinstance(node, ast.ClassDef) and node.name == "RoverHMI":
                for item in node.body:
                    if isinstance(item, ast.FunctionDef) and item.name == "__init__":
                        init_node = item
        self.assertIsNotNone(init_node)
        init_src = ast.get_source_segment(src, init_node) or ""
        self.assertIn("/fija.jpg", init_src)
        self.assertIn("/movil.jpg", init_src)
        self.assertIn('"fija": SnapshotWorker', init_src)
        self.assertIn('"movil": SnapshotWorker', init_src)

        spec_l = importlib.util.spec_from_file_location("laptop_hmi_layout_check", hmi_path)
        laptop_main = importlib.util.module_from_spec(spec_l)
        assert spec_l.loader is not None
        spec_l.loader.exec_module(laptop_main)
        txt, color = laptop_main.RoverHMI._format_camera_status("SIN VIDEO: esperando cámara", "Sin cámara")
        self.assertEqual(txt, "SIN VIDEO (503): Sin cámara")
        self.assertEqual(color, laptop_main.AMBER)
        self.assertTrue((LAPTOP_DIR / "muestras").is_dir())

        flag_fn = laptop_main.RoverHMI._format_detection_flag
        t_off, led_off, _, _ = flag_fn(None)
        self.assertIn("SIN CONEXIÓN", t_off)
        self.assertEqual(led_off, laptop_main.RED)

        t_none, led_none, _, _ = flag_fn({"vision": {"habilitada": True, "detectado": False}})
        self.assertIn("SIN FIGURA", t_none)
        self.assertEqual(led_none, "#5A6B82")

        t_amber, led_amber, _, _ = flag_fn(
            {"vision": {"habilitada": True, "detectado": True, "confirmado": False, "figura_actual": "Sin identificar"}}
        )
        self.assertIn("OBJETO NARANJA", t_amber)
        self.assertEqual(led_amber, laptop_main.AMBER)

        t_ok, led_ok, _, _ = flag_fn(
            {
                "vision": {
                    "habilitada": True,
                    "detectado": True,
                    "confirmado": True,
                    "figura_actual": "Cuadrado",
                    "centrado": True,
                }
            }
        )
        self.assertEqual(t_ok, "FIGURA: Cuadrado [CENTRADA]")
        self.assertEqual(led_ok, laptop_main.TEAL)

    def test_sample_sync_saves_object_timestamp_image_and_csv_in_muestras(self):
        from sample_sync import LaptopSampleSync
        from datetime import datetime, timezone
        from vision_hu.capture import save_capture

        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            detector = HuShapeDetector()
            sq = _make_square_frame()
            analysis = None
            for _ in range(4):
                analysis = detector.analyze(sq, update_tracker=True)

            ts = datetime(2026, 12, 2, 14, 15, 32, 456000, tzinfo=timezone.utc)
            st = RoverStatus(
                yaw_deg=88.5,
                us1_cm=34.2,
                us2_cm=41.7,
                arm_base_deg=95,
                arm_elbow_deg=60,
                temperature_c=24.8,
                ldr_pct=62.3,
            )
            p_sq, r_sq = save_capture(
                sq,
                ts,
                analysis.primary,
                st,
                folder=base / "direct_capturas",
                csv_path=base / "direct.csv",
            )
            self.assertEqual(p_sq.name, "Cuadrado_20261202_141532_456.jpg")
            self.assertEqual(r_sq["imagen_path"], "direct_capturas/Cuadrado_20261202_141532_456.jpg")

            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            p_none, _ = save_capture(
                blank,
                ts,
                None,
                st,
                folder=base / "direct_capturas",
                csv_path=base / "direct.csv",
            )
            self.assertEqual(p_none.name, "SIN_MARCADOR_20261202_141532_456.jpg")

            ctrl = _SimController()
            ctrl.start()
            done = threading.Event()
            vm = HuVisionManager(
                ctrl,
                notify=lambda msg, addr: done.set() if "CAPTURA_GUARDADA" in msg else None,
                snapshot_provider=lambda max_age_s=2.0: (sq, analysis, time.monotonic()),
                detector=detector,
                capturas_dir=base / "pi_capturas",
                csv_path=base / "pi_resultados.csv",
            )
            http_srv = HMIImageServer(
                rover_udp_server=None,
                ip="127.0.0.1",
                port=0,
                vision_manager=vm,
            )
            http_srv._thread.start()
            opener = build_opener(ProxyHandler({}))
            try:
                vm.handle_command("CAPTURAR", ("127.0.0.1", 5555))
                self.assertTrue(done.wait(timeout=3.0))

                with opener.open(
                    Request(f"http://127.0.0.1:{http_srv.port}/estado"),
                    timeout=2.0,
                ) as resp:
                    estado = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(estado["vision"]["capturas_total"], 1)
                self.assertTrue(estado["vision"]["ultima_captura"].startswith("Cuadrado_"))

                with self.assertRaises(HTTPError) as trav_ctx:
                    opener.open(
                        Request(f"http://127.0.0.1:{http_srv.port}/capturas/..%2Fconfig.json"),
                        timeout=2.0,
                    )
                self.assertEqual(trav_ctx.exception.code, 404)
                trav_ctx.exception.close()

                muestras_dir = base / "laptop_muestras"
                saved_notifications: list[str] = []
                syncer = LaptopSampleSync(
                    "127.0.0.1",
                    http_srv.port,
                    muestras_dir=muestras_dir,
                    on_saved=lambda p, row: saved_notifications.append(p.name),
                )
                first_batch = syncer.sync_once()
                self.assertEqual(len(first_batch), 1)
                img_path, row = first_batch[0]
                self.assertTrue(img_path.is_file())
                self.assertTrue(re.match(r"^Cuadrado_\d{8}_\d{6}_\d{3}\.jpg$", img_path.name))
                self.assertEqual(row["imagen_path"], img_path.name)
                self.assertEqual(saved_notifications, [img_path.name])

                self.assertEqual(syncer.sync_once(), [])

                syncer_restarted = LaptopSampleSync(
                    "127.0.0.1",
                    http_srv.port,
                    muestras_dir=muestras_dir,
                )
                self.assertEqual(syncer_restarted.sync_once(), [])

                with (muestras_dir / "muestras.csv").open(newline="", encoding="utf-8") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(len(rows), 1)
                self.assertEqual(set(rows[0]), set(COLUMNS))
                self.assertTrue(rows[0]["timestamp"])
                self.assertEqual(rows[0]["temperatura_c"], "24.5")
                self.assertEqual(rows[0]["ldr_pct"], "65.0")
                self.assertTrue((muestras_dir / rows[0]["imagen_path"]).is_file())
            finally:
                http_srv._http.shutdown()
                http_srv._http.server_close()
                if http_srv._thread.is_alive():
                    http_srv._thread.join(timeout=1.0)
                vm.shutdown()
                ctrl.stop()

    def test_adjust_moves_servos_and_auto_inverts_sign(self):
        for servo_sign in (1, -1):
            ctrl = _SimController()
            ctrl.start()
            with TemporaryDirectory() as tmp:
                base = Path(tmp)
                cfg_data = json.loads((RASP_DIR / "vision_hu" / "config.json").read_text(encoding="utf-8"))
                cfg_data["templates_dir"] = str(RASP_DIR / "vision_hu" / "shape_templates")
                cfg_data["adjust"]["enabled"] = True
                cfg_data["adjust"]["jacobian_px_per_degree"] = [[8.0, 0.0], [0.0, 8.0]]
                cfg_data["adjust"]["settle_s"] = 0.01
                cfg_data["adjust"]["stable_frames"] = 3
                cfg_data["adjust"]["timeout_s"] = 8.0
                cfg_path = base / "config.json"
                cfg_path.write_text(json.dumps(cfg_data), encoding="utf-8")

                detector = HuShapeDetector(config_path=cfg_path)
                target_b, target_e = (100, 35) if servo_sign == 1 else (80, 15)
                events: list[str] = []
                done = threading.Event()

                def _notify(msg, addr):
                    events.append(msg)
                    if "[VISION] LISTO" in msg or "[VISION][ERROR]" in msg:
                        done.set()

                def _dynamic_frame(after_ts=0.0, timeout=2.0):
                    time.sleep(0.005)
                    cur_b = ctrl._arduino._sim_arm_b
                    cur_e = ctrl._arduino._sim_arm_e
                    cx = int(round(320 + servo_sign * 8.0 * (cur_b - target_b)))
                    cy = int(round(240 + servo_sign * 8.0 * (cur_e - target_e)))
                    return _make_square_frame(cx, cy), time.monotonic()

                brazo_cmds: list[str] = []
                orig_exec = ctrl.execute_command

                def _spy_exec(cmd: str, defer_events: bool = False) -> str:
                    if cmd.startswith("BRAZO "):
                        brazo_cmds.append(cmd)
                    return orig_exec(cmd, defer_events=defer_events)

                ctrl.execute_command = _spy_exec  # type: ignore[method-assign]
                vm = HuVisionManager(
                    ctrl,
                    notify=_notify,
                    frame_provider=_dynamic_frame,
                    detector=detector,
                )
                try:
                    reply = vm.handle_command("AJUSTAR", ("127.0.0.1", 5555))
                    self.assertIn("AJUSTANDO", reply)
                    self.assertTrue(done.wait(timeout=6.0), f"Eventos (sign={servo_sign}): {events}")
                    self.assertEqual(vm.state, VisionState.READY, f"Eventos (sign={servo_sign}): {events}")
                    self.assertGreater(len(brazo_cmds), 0)
                    self.assertTrue(any("[VISION] LISTO" in e and "brazo=(" in e for e in events))
                    self.assertLessEqual(abs(ctrl._arduino._sim_arm_b - target_b), 3)
                    self.assertLessEqual(abs(ctrl._arduino._sim_arm_e - target_e), 3)
                finally:
                    vm.shutdown()
                    ctrl.stop()

    def test_estado_includes_mobile_camera_figure_and_confirmado_flag(self):
        ctrl = _SimController()
        ctrl.start()
        detector = HuShapeDetector()
        hub = ArmVisionCameraHub(usb="/dev/video2", vision_enabled=True, detector=detector)
        vm = HuVisionManager(
            ctrl,
            snapshot_provider=hub.get_latest_snapshot,
            detector=detector,
        )
        hub.set_vision_manager(vm)
        srv = UDPRoverServer(
            controller=ctrl,
            udp_ip="127.0.0.1",
            udp_port=0,
            camera_port=0,
            vision_manager=vm,
        )
        http_srv = HMIImageServer(
            rover_udp_server=srv,
            ip="127.0.0.1",
            port=0,
            arm_hub=hub,
            vision_manager=vm,
        )
        srv.start()
        http_srv._thread.start()
        port = srv._sock.getsockname()[1]
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(2.0)
        opener = build_opener(ProxyHandler({}))

        def _rpc(msg: str) -> str:
            sock.sendto(msg.encode("utf-8"), ("127.0.0.1", port))
            data, _ = sock.recvfrom(2048)
            return data.decode("utf-8")

        try:
            sq = _make_square_frame()
            for _ in range(4):
                annotated, analysis, info = hub.process_frame(sq, detector)
            ok, enc = cv2.imencode(".jpg", annotated)
            self.assertTrue(ok)
            hub._publish_raw_frame(sq, enc.tobytes(), vision_info=info, analysis=analysis)

            with opener.open(Request(f"http://127.0.0.1:{http_srv.port}/estado"), timeout=2.0) as resp:
                estado_json = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(estado_json["vision"]["confirmado"])

            estado_txt = _rpc("ESTADO")
            self.assertIn("Temp=", estado_txt)
            self.assertIn("LDR=", estado_txt)
            self.assertIn("Cámara móvil=Cuadrado (", estado_txt)

            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            for _ in range(6):
                ann_b, ana_b, inf_b = hub.process_frame(blank, detector)
            ok_b, enc_b = cv2.imencode(".jpg", ann_b)
            self.assertTrue(ok_b)
            hub._publish_raw_frame(blank, enc_b.tobytes(), vision_info=inf_b, analysis=ana_b)

            estado_empty = _rpc("ESTADO")
            self.assertIn("Cámara móvil=Sin figura en vista", estado_empty)
        finally:
            sock.close()
            http_srv._http.shutdown()
            http_srv._http.server_close()
            if http_srv._thread.is_alive():
                http_srv._thread.join(timeout=1.0)
            srv.shutdown()
            ctrl.stop()


if __name__ == "__main__":
    unittest.main()
