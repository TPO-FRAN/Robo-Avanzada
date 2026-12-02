"""Configuración del módulo vision_hu (basado en prueba_vision_hu_v2)."""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

BASE = Path(__file__).resolve().parent
CONFIG_PATH = BASE / "config.json"


@dataclass(frozen=True)
class VisionHuConfig:
    hsv_low: tuple[int, int, int]
    hsv_high: tuple[int, int, int]
    min_area: int
    kernel: int
    hu_weight: float
    geo_weight: float
    threshold: float
    margin: float
    history: int
    min_votes: int
    max_missing: int
    templates_dir: Path
    adjust_enabled: bool
    jacobian: tuple[tuple[float, float], tuple[float, float]] | None
    servo_limits: tuple[tuple[int, int], tuple[int, int]]
    tolerance_x: int
    tolerance_y: int
    stable_frames: int
    timeout_s: float
    settle_s: float
    max_servo_step_deg: float
    gain: float
    jpeg_quality: int


def load_config(path: Path = CONFIG_PATH) -> VisionHuConfig:
    cfg_path = Path(path)
    d = json.loads(cfg_path.read_text(encoding="utf-8"))

    hsv_low = tuple(int(v) for v in d["hsv_low"])
    hsv_high = tuple(int(v) for v in d["hsv_high"])
    if len(hsv_low) != 3 or len(hsv_high) != 3:
        raise ValueError("hsv_low y hsv_high deben tener 3 componentes [H, S, V]")

    templates_raw = Path(d.get("templates_dir", "shape_templates"))
    templates_dir = (
        templates_raw
        if templates_raw.is_absolute()
        else (cfg_path.resolve().parent / templates_raw)
    )

    adj = d["adjust"]
    j = adj.get("jacobian_px_per_degree")
    if j is not None:
        if len(j) != 2 or any(len(row) != 2 for row in j):
            raise ValueError("jacobian_px_per_degree debe ser matriz 2x2")
        j = tuple(tuple(float(val) for val in row) for row in j)

    limits = adj["servo_limits"]
    if len(limits) != 2 or any(len(pair) != 2 for pair in limits):
        raise ValueError("servo_limits debe contener 2 pares [min, max]")
    servo_limits = tuple((int(a), int(b)) for a, b in limits)

    out = VisionHuConfig(
        hsv_low=hsv_low,
        hsv_high=hsv_high,
        min_area=int(d["min_area"]),
        kernel=int(d["kernel"]),
        hu_weight=float(d["hu_weight"]),
        geo_weight=float(d["geo_weight"]),
        threshold=float(d["threshold"]),
        margin=float(d["margin"]),
        history=int(d["history"]),
        min_votes=int(d["min_votes"]),
        max_missing=int(d.get("max_missing", 5)),
        templates_dir=templates_dir,
        adjust_enabled=bool(adj["enabled"]),
        jacobian=j,
        servo_limits=servo_limits,
        tolerance_x=int(adj["tolerance_x_px"]),
        tolerance_y=int(adj["tolerance_y_px"]),
        stable_frames=int(adj["stable_frames"]),
        timeout_s=float(adj["timeout_s"]),
        settle_s=float(adj["settle_s"]),
        max_servo_step_deg=float(adj["max_servo_step_deg"]),
        gain=float(adj["gain"]),
        jpeg_quality=int(d["capture"]["jpeg_quality"]),
    )

    if out.min_area <= 0 or out.history < 1 or not (1 <= out.min_votes <= out.history):
        raise ValueError("min_area / history / min_votes fuera de rango")
    if min(out.hu_weight, out.geo_weight, out.threshold, out.margin) < 0:
        raise ValueError("Pesos y umbrales deben ser no negativos")
    if out.hu_weight + out.geo_weight <= 0:
        raise ValueError("Al menos un peso (hu_weight o geo_weight) debe ser > 0")
    if out.adjust_enabled and out.jacobian is None:
        raise ValueError("adjust.enabled=true requiere jacobian_px_per_degree calibrado")
    return out
