"""Pruebas offline de integración entre vision_system, hmi_stream, server y laptop."""
import importlib.util
import json
import socket
import sys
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

from client import RoverControlClient  # noqa: E402
from control import RoverController  # noqa: E402
from hmi_stream import ArmVisionCameraHub, HMIImageServer  # noqa: E402
from server import UDPRoverServer  # noqa: E402
from vision_system.classifier import ShapeClassifier  # noqa: E402
from vision_system.config import load_config  # noqa: E402
from vision_system.features import draw_overlay, extract_features  # noqa: E402
from vision_system.manager import VisionManager  # noqa: E402
from vision_system.segmentation import marker_contours, orange_mask  # noqa: E402
from vision_system.states import VisionState  # noqa: E402
from vision_system.tracking import TargetTracker  # noqa: E402


def _make_orange_marker_frame(cx: int = 320, cy: int = 240, half: int = 50) -> np.ndarray:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(img, (cx - half, cy - half), (cx + half, cy + half), (0, 145, 255), -1)
    return img


class _SimController(RoverController):
    def __init__(self):
        super().__init__(serial_port="COM_NON_EXISTENT_TEST")
        self._arduino.connect = lambda: False  # type: ignore[method-assign]


class TestHMIVisionIntegration(unittest.TestCase):
    def test_config_override_allows_unset_json(self):
        with self.assertRaises(RuntimeError):
            load_config()
        cfg = load_config(camera_override=("usb", "/dev/null"))
        self.assertEqual(cfg.source, "usb")
        self.assertEqual(cfg.usb, "/dev/null")
        self.assertIsNone(cfg.csi)

    def test_draw_overlay_preserves_raw_frame(self):
        raw = _make_orange_marker_frame()
        raw_copy = raw.copy()
        cfg = load_config(camera_override=("usb", "/dev/null"))
        contours = marker_contours(orange_mask(raw, cfg.hsv_min, cfg.hsv_max), cfg.min_area, cfg.max_area_ratio)
        feat = extract_features(contours[0])
        out = draw_overlay(
            raw,
            feat,
            "cuadrado",
            tolerance_xy=(cfg.tolerance_x, cfg.tolerance_y),
            status_text="LISTO | Modelo OK",
            centered=True,
        )
        self.assertTrue(np.array_equal(raw, raw_copy))
        self.assertFalse(np.array_equal(out, raw))

    def test_arm_hub_process_frame_detects_centered_marker(self):
        raw = _make_orange_marker_frame(320, 240)
        raw_before = raw.copy()
        cfg = load_config(camera_override=("usb", "/dev/null"))
        hub = ArmVisionCameraHub(usb="/dev/null", vision_enabled=True)
        tracker = TargetTracker(cfg.max_target_jump_px)
        classifier = ShapeClassifier(model_path=Path("__non_existent_model__.joblib"))

        annotated, info = hub.process_frame(raw, cfg, tracker, classifier)
        self.assertTrue(np.array_equal(raw, raw_before))
        self.assertFalse(np.array_equal(annotated, raw))
        self.assertTrue(info["detectado"])
        self.assertTrue(info["centrado"])
        self.assertGreater(info["area_px2"], 8000)

    def test_vision_manager_uses_shared_provider_without_reopening_camera(self):
        ctrl = _SimController()
        ctrl.start()
        hub = ArmVisionCameraHub(usb="/dev/null", vision_enabled=True)
        notifications: list[str] = []
        done = threading.Event()

        def _notify(msg, addr):
            notifications.append(msg)
            if "[VISION] LISTO" in msg or "[VISION][ERROR]" in msg:
                done.set()

        vm = VisionManager(
            ctrl,
            notify=_notify,
            frame_provider=hub.wait_next_raw_frame,
            camera_override=("usb", "/dev/null"),
        )
        hub.set_vision_manager(vm)
        stop_feed = threading.Event()
        raw = _make_orange_marker_frame(320, 240)
        ok, enc = cv2.imencode(".jpg", raw)
        self.assertTrue(ok)
        jpg = enc.tobytes()

        def _feeder():
            while not stop_feed.is_set():
                hub._publish_raw_frame(raw, jpg)
                stop_feed.wait(0.02)

        feeder = threading.Thread(target=_feeder, daemon=True)
        feeder.start()
        try:
            with patch("vision_system.manager.CamaraMovil", side_effect=AssertionError("No debe abrir CamaraMovil")):
                reply = vm.handle_command("AJUSTAR", ("127.0.0.1", 5555))
                self.assertIn("AJUSTANDO", reply)
                self.assertTrue(done.wait(timeout=3.0), f"Notificaciones: {notifications}")
                self.assertEqual(vm.state, VisionState.READY)
                self.assertTrue(any("[VISION] LISTO" in m for m in notifications))
        finally:
            stop_feed.set()
            feeder.join(timeout=1.0)
            vm.shutdown()
            ctrl.stop()

    def test_http_server_serves_movil_and_estado_without_fija(self):
        raw = _make_orange_marker_frame(320, 240)
        cfg = load_config(camera_override=("usb", "/dev/null"))
        hub = ArmVisionCameraHub(usb="/dev/null", vision_enabled=True)
        tracker = TargetTracker(cfg.max_target_jump_px)
        classifier = ShapeClassifier(model_path=Path("__non_existent_model__.joblib"))
        annotated, info = hub.process_frame(raw, cfg, tracker, classifier)
        ok, enc = cv2.imencode(".jpg", annotated)
        self.assertTrue(ok)
        hub._publish_raw_frame(raw, enc.tobytes(), vision_info=info)

        http_srv = HMIImageServer(rover_udp_server=None, ip="127.0.0.1", port=0, arm_hub=hub)
        # Evita lanzar el hilo real de cámara hardware en start(): solo iniciamos el hilo HTTP.
        http_srv._thread.start()
        opener = build_opener(ProxyHandler({}))
        try:
            base = f"http://127.0.0.1:{http_srv.port}"
            with opener.open(Request(f"{base}/movil.jpg"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("Content-Type"), "image/jpeg")
                self.assertTrue(resp.read().startswith(b"\xff\xd8\xff"))

            with self.assertRaises(HTTPError) as ctx:
                opener.open(Request(f"{base}/fija.jpg"), timeout=2.0)
            self.assertEqual(ctx.exception.code, 503)

            with opener.open(Request(f"{base}/estado"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["movil_configurada"])
                self.assertIn("vision", data)
                self.assertTrue(data["vision"]["detectado"])
                self.assertTrue(data["vision"]["centrado"])
        finally:
            http_srv._http.shutdown()
            http_srv._http.server_close()
            if http_srv._thread.is_alive():
                http_srv._thread.join(timeout=1.0)

    def test_http_fixed_usb_is_independent_of_arm_and_aruco(self):
        class FakeAerial:
            def get_camera_pose(self):
                return {"connected": True, "age_s": 0.0}

            def get_latest_image_b64(self):
                raise AssertionError("La cámara fija USB no debe leer ArUco")

        arm = ArmVisionCameraHub(usb="/dev/video2", vision_enabled=True)
        http_srv = HMIImageServer(FakeAerial(), ip="127.0.0.1", port=0,
                                  fixed_usb="/dev/video0", arm_hub=arm)
        try:
            self.assertFalse(http_srv.fixed.vision_enabled)
            self.assertIsNot(http_srv.fixed, arm)
            raw_fixed = np.zeros((48, 64, 3), dtype=np.uint8)
            raw_arm = _make_orange_marker_frame()
            ok, fixed_enc = cv2.imencode(".jpg", raw_fixed)
            self.assertTrue(ok)
            ok, arm_enc = cv2.imencode(".jpg", raw_arm)
            self.assertTrue(ok)
            fixed_jpg, arm_jpg = fixed_enc.tobytes(), arm_enc.tobytes()
            http_srv.fixed._publish_raw_frame(raw_fixed, fixed_jpg)
            arm._publish_raw_frame(raw_arm, arm_jpg)
            http_srv._thread.start()
            opener = build_opener(ProxyHandler({}))
            base = f"http://127.0.0.1:{http_srv.port}"
            with opener.open(f"{base}/fija.jpg", timeout=2.0) as resp:
                self.assertEqual(resp.read(), fixed_jpg)
            with opener.open(f"{base}/movil.jpg", timeout=2.0) as resp:
                self.assertEqual(resp.read(), arm_jpg)
            with opener.open(f"{base}/estado", timeout=2.0) as resp:
                data = json.loads(resp.read())
                self.assertTrue(data["fija_actualizada"])
                self.assertTrue(data["aruco_conectada"])
            with http_srv.fixed._lock:
                http_srv.fixed._timestamp = time.monotonic() - 10
            with self.assertRaises(HTTPError) as ctx:
                opener.open(f"{base}/fija.jpg", timeout=2.0)
            self.assertEqual(ctx.exception.code, 503)
            with opener.open(f"{base}/estado", timeout=2.0) as resp:
                data = json.loads(resp.read())
                self.assertFalse(data["fija_actualizada"])
                self.assertTrue(data["aruco_conectada"])
        finally:
            if http_srv._thread.is_alive():
                http_srv.shutdown()
            else:
                http_srv._http.server_close()

    def test_http_rejects_duplicate_usb_device(self):
        with self.assertRaisesRegex(ValueError, "dispositivos USB distintos"):
            HMIImageServer(ip="127.0.0.1", port=0,
                           fixed_usb="0", mobile_usb="/dev/video0")

    def test_udp_server_vision_dispatch_and_preemption(self):
        ctrl = _SimController()
        ctrl.start()
        vm = VisionManager(ctrl, camera_override=("usb", "/dev/null"))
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
            self.assertIn("CANCELADO", _rpc("CANCELAR"))

            self.assertIn("Modo AUTO activado", _rpc("AUTO"))
            self.assertIn("Modo AUTO activo", _rpc("AJUSTAR"))
            self.assertIn("Modo MANU activado", _rpc("MANU"))

            with vm._guard:
                vm.state = VisionState.READY
            _rpc("ADELANTE 40")
            self.assertEqual(vm.state, VisionState.CANCELLED)

            with vm._guard:
                vm.state = VisionState.READY
            _rpc("ALTO")
            self.assertEqual(vm.state, VisionState.CANCELLED)
        finally:
            sock.close()
            srv.shutdown()
            ctrl.stop()

    def test_client_cancelar_resets_nav_mode_to_manu(self):
        client = RoverControlClient(server_ip="127.0.0.1", server_port=2222, spawn_monitor=False)
        try:
            sent = []
            client.send_command = lambda cmd: sent.append(cmd)  # type: ignore[method-assign]
            client._nav_mode = "AUTO"
            keep_running = client._process_cli_entry("CANCELAR")
            self.assertTrue(keep_running)
            self.assertEqual(client._nav_mode, "MANU")
            self.assertEqual(sent, ["CANCELAR"])
        finally:
            client.close()

    def test_main_resolve_camera_sources_defaults_override_and_disable(self):
        spec = importlib.util.spec_from_file_location("raspberry_main_mod", RASP_DIR / "main.py")
        rasp_main = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(rasp_main)

        self.assertEqual(
            rasp_main.resolve_camera_sources(configured_reader=lambda: (None, None)),
            (rasp_main.DEFAULT_FIXED_USB, rasp_main.DEFAULT_MOBILE_USB, None),
        )
        self.assertEqual(
            rasp_main.resolve_camera_sources(
                fixed_usb="/dev/video4",
                mobile_usb="/dev/video6",
                configured_reader=lambda: (None, None),
            ),
            ("/dev/video4", "/dev/video6", None),
        )
        self.assertEqual(
            rasp_main.resolve_camera_sources(
                mobile_csi=0,
                configured_reader=lambda: (None, None),
            ),
            (rasp_main.DEFAULT_FIXED_USB, None, 0),
        )
        self.assertEqual(
            rasp_main.resolve_camera_sources(
                fixed_usb="none",
                mobile_usb="off",
                configured_reader=lambda: (None, None),
            ),
            (None, None, None),
        )

    def test_http_unplugged_cameras_report_errors_and_recover(self):
        http_srv = HMIImageServer(
            rover_udp_server=None,
            ip="127.0.0.1",
            port=0,
            fixed_usb="/dev/v4l/by-id/fake-ugreen-missing",
            mobile_usb="/dev/v4l/by-id/fake-arm-missing",
        )
        http_srv._thread.start()
        opener = build_opener(ProxyHandler({}))
        try:
            base = f"http://127.0.0.1:{http_srv.port}"
            for ep in ("/fija.jpg", "/movil.jpg"):
                with self.assertRaises(HTTPError) as ctx:
                    opener.open(Request(f"{base}{ep}"), timeout=2.0)
                self.assertEqual(ctx.exception.code, 503)

            with opener.open(Request(f"{base}/estado"), timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["fija_configurada"])
                self.assertFalse(data["fija_conectada"])
                self.assertTrue(data["fija_error"])
                self.assertTrue(data["movil_configurada"])
                self.assertFalse(data["movil_conectada"])
                self.assertFalse(data["movil_actualizada"])
                self.assertTrue(data["movil_error"])

            raw = _make_orange_marker_frame()
            ok, enc = cv2.imencode(".jpg", raw)
            self.assertTrue(ok)
            jpg = enc.tobytes()
            http_srv.fixed._publish_raw_frame(raw, jpg)
            http_srv.mobile._publish_raw_frame(raw, jpg)

            with opener.open(Request(f"{base}/fija.jpg"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.read(), jpg)
            with opener.open(Request(f"{base}/movil.jpg"), timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.read(), jpg)
            with opener.open(Request(f"{base}/estado"), timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["fija_conectada"])
                self.assertTrue(data["movil_conectada"])
                self.assertTrue(data["movil_actualizada"])
                self.assertEqual(data["fija_error"], "")
                self.assertEqual(data["movil_error"], "")
        finally:
            if http_srv._thread.is_alive():
                http_srv._http.shutdown()
            http_srv._http.server_close()
            if http_srv._thread.is_alive():
                http_srv._thread.join(timeout=1.0)

    def test_hmi_format_camera_status_shows_503_error_and_recovers(self):
        spec = importlib.util.spec_from_file_location("laptop_hmi_main", LAPTOP_DIR / "main.py")
        laptop_main = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(laptop_main)

        text_503, color_503 = laptop_main.RoverHMI._format_camera_status(
            "SIN VIDEO: esperando cámara",
            "No se pudo abrir la cámara USB seleccionada",
        )
        self.assertIn("SIN VIDEO (503):", text_503)
        self.assertIn("No se pudo abrir", text_503)
        self.assertEqual(color_503, laptop_main.AMBER)

        text_ok, color_ok = laptop_main.RoverHMI._format_camera_status(
            "RECIBIENDO VIDEO",
            "Error viejo",
        )
        self.assertEqual(text_ok, "RECIBIENDO VIDEO")
        self.assertEqual(color_ok, laptop_main.TEAL)


if __name__ == "__main__":
    unittest.main()
