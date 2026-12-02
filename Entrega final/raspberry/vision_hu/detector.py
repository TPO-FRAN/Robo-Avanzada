"""Detector de figuras naranjas basado en prueba_vision_hu_v2 (Hu + geometría + votación temporal)."""
from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import threading

import cv2
import numpy as np

from .config import CONFIG_PATH, VisionHuConfig, load_config

LABELS = {
    "square": "Cuadrado",
    "triangle": "Triangulo",
    "irregular_1": "Irregular 1",
    "irregular_2": "Irregular 2",
}
CLASS_INDEX_MAP = {
    "1": "square",
    "2": "triangle",
    "3": "irregular_1",
    "4": "irregular_2",
}


@dataclass
class Reference:
    name: str
    contour: np.ndarray
    features: np.ndarray
    path: Path


@dataclass
class Detection:
    contour: np.ndarray
    rect: tuple[int, int, int, int]
    area: float
    label: str | None
    score: float
    runner_up: float
    template: str


@dataclass
class Track:
    track_id: int
    rect: tuple[int, int, int, int]
    history: deque = field(default_factory=lambda: deque(maxlen=7))
    missed: int = 0
    label: str | None = None
    detection: Detection | None = None


@dataclass(frozen=True)
class PrimaryTarget:
    class_key: str | None
    label: str
    score: float
    runner_up: float
    template: str
    cx: float
    cy: float
    area_px2: float
    hu: tuple[float, ...]
    rect: tuple[int, int, int, int]
    contour: np.ndarray
    centered: bool
    confirmed: bool


@dataclass
class FrameAnalysis:
    tracks: list[Track]
    contours: list[np.ndarray]
    primary: PrimaryTarget | None
    image_shape: tuple[int, ...]


def geometry_features(cnt: np.ndarray) -> np.ndarray:
    """Rasgos aproximadamente invariantes a escala y rotación."""
    area = max(cv2.contourArea(cnt), 1.0)
    perimeter = max(cv2.arcLength(cnt, True), 1.0)
    hull = cv2.convexHull(cnt)
    hull_area = max(cv2.contourArea(hull), 1.0)
    rr = cv2.minAreaRect(cnt)
    side1, side2 = rr[1]
    rectangle_area = max(side1 * side2, 1.0)
    rectangularity = min(1.0, area / rectangle_area)
    side_ratio = min(side1, side2) / max(side1, side2, 1.0)
    solidity = min(1.0, area / hull_area)
    circularity = min(1.0, 4.0 * np.pi * area / (perimeter * perimeter))
    poly = cv2.approxPolyDP(cnt, 0.025 * perimeter, True)
    vertices = min(len(poly), 16) / 16.0
    return np.array(
        [solidity, rectangularity, side_ratio, circularity, vertices],
        dtype=np.float64,
    )


def extract_contours(mask: np.ndarray, min_area: int) -> list[np.ndarray]:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [
        cnt
        for cnt in sorted(contours, key=cv2.contourArea, reverse=True)
        if cv2.contourArea(cnt) >= min_area
    ]


def load_templates(folder: Path) -> dict[str, list[Reference]]:
    """Acepta legacy NAME.png y nuevas NAME/*.png, con varias muestras."""
    refs: dict[str, list[Reference]] = {name: [] for name in LABELS}
    for name in LABELS:
        paths = [folder / f"{name}.png"] if (folder / f"{name}.png").exists() else []
        if (folder / name).is_dir():
            paths += sorted((folder / name).glob("*.png"))
        for path in paths:
            try:
                data = np.fromfile(str(path), dtype=np.uint8)
                img = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)
            except OSError:
                img = None
            if img is None:
                print(f"[AVISO] No se pudo leer {path}")
                continue
            _, binary = cv2.threshold(img, 127, 255, cv2.THRESH_BINARY)
            contours = extract_contours(binary, 100)
            if contours:
                cnt = contours[0]
                refs[name].append(Reference(name, cnt, geometry_features(cnt), path))
    return refs


def segment(
    frame: np.ndarray,
    low: tuple[int, int, int],
    high: tuple[int, int, int],
    kernel_size: int,
) -> np.ndarray:
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.asarray(low, np.uint8), np.asarray(high, np.uint8))
    if kernel_size > 1:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def match_contour(
    cnt: np.ndarray,
    refs: dict[str, list[Reference]],
    hu_weight: float,
    geo_weight: float,
    threshold: float,
    margin: float,
) -> tuple[str | None, float, float, str]:
    feats = geometry_features(cnt)
    scales = np.array([0.16, 0.22, 0.35, 0.25, 0.25])
    weights = np.array([1.5, 1.7, 0.6, 1.0, 0.5])
    scores = []
    for name, samples in refs.items():
        if not samples:
            continue
        sample_scores = []
        for ref in samples:
            hu = cv2.matchShapes(cnt, ref.contour, cv2.CONTOURS_MATCH_I1, 0.0)
            hu_cost = min(float(hu), 1.0) / 0.15
            geo_cost = float(np.average(np.abs(feats - ref.features) / scales, weights=weights))
            cost = hu_weight * hu_cost + geo_weight * geo_cost
            sample_scores.append((cost, str(ref.path)))
        best = min(sample_scores, key=lambda item: item[0])
        scores.append((best[0], name, best[1]))
    scores.sort()
    if not scores:
        return None, float("inf"), float("inf"), ""
    best, name, path = scores[0]
    runner_up = scores[1][0] if len(scores) > 1 else float("inf")
    accepted = best <= threshold and runner_up - best >= margin
    return (name if accepted else None), best, runner_up, path


def bbox_iou(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = max(ax, bx), max(ay, by)
    x2, y2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    intersection = max(0, x2 - x1) * max(0, y2 - y1)
    union = aw * ah + bw * bh - intersection
    return intersection / union if union else 0.0


class TemporalTracker:
    def __init__(self, history: int = 7, min_votes: int = 3, max_missing: int = 5):
        self.tracks: list[Track] = []
        self.next_id = 0
        self.history = history
        self.min_votes = min_votes
        self.max_missing = max_missing

    def update(self, detections: list[Detection]) -> list[Track]:
        unmatched = set(range(len(detections)))
        pairs = sorted(
            (
                (bbox_iou(t.rect, d.rect), ti, di)
                for ti, t in enumerate(self.tracks)
                for di, d in enumerate(detections)
            ),
            reverse=True,
        )
        used_tracks: set[int] = set()
        for iou, ti, di in pairs:
            if iou < 0.18 or ti in used_tracks or di not in unmatched:
                continue
            t, d = self.tracks[ti], detections[di]
            t.rect, t.detection, t.missed = d.rect, d, 0
            t.history.append(d.label)
            used_tracks.add(ti)
            unmatched.remove(di)
        for ti, t in enumerate(self.tracks):
            if ti not in used_tracks:
                t.missed += 1
                t.history.append(None)
                t.detection = None
        for di in unmatched:
            d = detections[di]
            self.next_id += 1
            t = Track(self.next_id, d.rect, deque(maxlen=self.history))
            t.history.append(d.label)
            t.detection = d
            self.tracks.append(t)
        self.tracks = [t for t in self.tracks if t.missed <= self.max_missing]
        for t in self.tracks:
            counts = Counter(x for x in t.history if x is not None)
            if not counts:
                t.label = None
                continue
            label, votes = counts.most_common(1)[0]
            if votes >= self.min_votes and votes > len(t.history) / 2:
                t.label = label
            elif t.label is not None and t.history.count(t.label) >= 2:
                pass
            else:
                t.label = None
        return self.tracks


def save_template(cnt: np.ndarray, name: str, folder: Path) -> Path:
    x, y, w, h = cv2.boundingRect(cnt)
    pad = max(10, int(0.12 * max(w, h)))
    binary = np.zeros((h + 2 * pad, w + 2 * pad), np.uint8)
    shifted = cnt.copy()
    shifted[:, 0, 0] -= x - pad
    shifted[:, 0, 1] -= y - pad
    cv2.drawContours(binary, [shifted], -1, 255, thickness=cv2.FILLED)
    target_dir = folder / name
    target_dir.mkdir(parents=True, exist_ok=True)
    path = target_dir / f"camera_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
    ok, encoded = cv2.imencode(".png", binary)
    if not ok:
        raise OSError(f"No se pudo codificar {path}")
    path.write_bytes(encoded.tobytes())
    return path


class HuShapeDetector:
    """Detector thread-safe con plantillas Hu/geométricas y estabilización temporal."""

    def __init__(self, config_path: Path | None = None):
        self.config_path = Path(config_path) if config_path is not None else CONFIG_PATH
        self._lock = threading.RLock()
        self.cfg: VisionHuConfig = load_config(self.config_path)
        self.refs: dict[str, list[Reference]] = load_templates(self.cfg.templates_dir)
        self.tracker = TemporalTracker(
            self.cfg.history, self.cfg.min_votes, self.cfg.max_missing
        )

    def template_counts(self) -> dict[str, int]:
        with self._lock:
            return {name: len(items) for name, items in self.refs.items()}

    def total_templates(self) -> int:
        with self._lock:
            return sum(len(items) for items in self.refs.values())

    def reload_templates(self) -> dict[str, int]:
        with self._lock:
            self.cfg = load_config(self.config_path)
            self.refs = load_templates(self.cfg.templates_dir)
            self.tracker = TemporalTracker(
                self.cfg.history, self.cfg.min_votes, self.cfg.max_missing
            )
            return self.template_counts()

    def _build_primary(self, track: Track, image_shape: tuple[int, ...]) -> PrimaryTarget | None:
        d = track.detection
        if d is None:
            return None
        m = cv2.moments(d.contour)
        if abs(m["m00"]) > 1e-12:
            cx = float(m["m10"] / m["m00"])
            cy = float(m["m01"] / m["m00"])
            hu = tuple(float(v) for v in cv2.HuMoments(m).ravel())
        else:
            x, y, w, h = d.rect
            cx = float(x + w / 2.0)
            cy = float(y + h / 2.0)
            hu = (0.0,) * 7

        img_h, img_w = image_shape[:2]
        centered = (
            abs(cx - img_w / 2.0) <= self.cfg.tolerance_x
            and abs(cy - img_h / 2.0) <= self.cfg.tolerance_y
        )
        confirmed = track.label is not None
        class_key = track.label if confirmed else None
        label = LABELS.get(class_key, "Sin identificar") if class_key else "Sin identificar"
        return PrimaryTarget(
            class_key=class_key,
            label=label,
            score=float(d.score),
            runner_up=float(d.runner_up),
            template=d.template,
            cx=cx,
            cy=cy,
            area_px2=float(d.area),
            hu=hu,
            rect=d.rect,
            contour=d.contour,
            centered=centered,
            confirmed=confirmed,
        )

    def analyze(
        self,
        frame_bgr: np.ndarray,
        *,
        update_tracker: bool = True,
        tracker: TemporalTracker | None = None,
    ) -> FrameAnalysis:
        with self._lock:
            cfg = self.cfg
            mask = segment(frame_bgr, cfg.hsv_low, cfg.hsv_high, cfg.kernel)
            contours = extract_contours(mask, cfg.min_area)
            detections: list[Detection] = []
            for cnt in contours:
                name, score, runner_up, template = match_contour(
                    cnt,
                    self.refs,
                    cfg.hu_weight,
                    cfg.geo_weight,
                    cfg.threshold,
                    cfg.margin,
                )
                detections.append(
                    Detection(
                        contour=cnt,
                        rect=cv2.boundingRect(cnt),
                        area=float(cv2.contourArea(cnt)),
                        label=name,
                        score=float(score),
                        runner_up=float(runner_up),
                        template=template,
                    )
                )

            if update_tracker:
                active_tracker = tracker if tracker is not None else self.tracker
                tracks = list(active_tracker.update(detections))
            else:
                tracks = []
                for idx, d in enumerate(detections, start=1):
                    t = Track(idx, d.rect, deque([d.label], maxlen=1), label=d.label, detection=d)
                    tracks.append(t)

            active = [t for t in tracks if t.detection is not None]
            confirmed_tracks = [t for t in active if t.label is not None]
            primary_track = None
            if confirmed_tracks:
                primary_track = max(confirmed_tracks, key=lambda t: t.detection.area)
            elif active:
                primary_track = max(active, key=lambda t: t.detection.area)

            primary = (
                self._build_primary(primary_track, frame_bgr.shape)
                if primary_track is not None
                else None
            )
            return FrameAnalysis(
                tracks=tracks,
                contours=contours,
                primary=primary,
                image_shape=frame_bgr.shape,
            )

    @staticmethod
    def resolve_class_key(selector: str) -> str:
        clean = selector.strip().lower().replace("-", "_")
        if clean in CLASS_INDEX_MAP:
            return CLASS_INDEX_MAP[clean]
        if clean in LABELS:
            return clean
        for key, human in LABELS.items():
            if clean == human.lower().replace(" ", "_"):
                return key
        raise ValueError(
            "Clase inválida. Usa 1..4 o square/triangle/irregular_1/irregular_2."
        )

    def save_template_from_frame(self, frame_bgr: np.ndarray, class_selector: str) -> tuple[Path, str]:
        class_key = self.resolve_class_key(class_selector)
        with self._lock:
            mask = segment(frame_bgr, self.cfg.hsv_low, self.cfg.hsv_high, self.cfg.kernel)
            contours = extract_contours(mask, self.cfg.min_area)
            if not contours:
                raise RuntimeError("No hay ninguna figura naranja suficientemente grande para plantilla.")
            path = save_template(contours[0], class_key, self.cfg.templates_dir)
            self.reload_templates()
            return path, LABELS[class_key]

    def draw_overlay(
        self,
        frame_bgr: np.ndarray,
        analysis: FrameAnalysis,
        *,
        status_text: str | None = None,
    ) -> np.ndarray:
        """Dibuja detecciones y guía central sobre una copia del frame sin mutar la imagen original."""
        display = frame_bgr.copy()
        h, w = display.shape[:2]
        cx_img, cy_img = w // 2, h // 2

        with self._lock:
            tx, ty = self.cfg.tolerance_x, self.cfg.tolerance_y
            total_tpl = self.total_templates()

        if tx > 0 and ty > 0:
            box_color = (
                (0, 220, 100)
                if (analysis.primary is not None and analysis.primary.centered)
                else (0, 215, 255)
            )
            cv2.rectangle(
                display,
                (max(0, cx_img - tx), max(0, cy_img - ty)),
                (min(w - 1, cx_img + tx), min(h - 1, cy_img + ty)),
                box_color,
                2,
            )

        cv2.drawMarker(display, (cx_img, cy_img), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)

        for t in analysis.tracks:
            if t.detection is None:
                continue
            d = t.detection
            valid = t.label is not None
            color = (0, 220, 0) if valid else (0, 0, 255)
            x, y, bw, bh = d.rect
            cv2.drawContours(display, [d.contour], -1, color, 2)
            cv2.rectangle(display, (x, y), (x + bw, y + bh), color, 1)
            label = LABELS.get(t.label, "Sin identificar") if valid else "Sin identificar"
            score_txt = f"{d.score:.2f}" if np.isfinite(d.score) else "inf"
            runner_txt = f"{d.runner_up:.2f}" if np.isfinite(d.runner_up) else "inf"
            annotation = f"{label} | {score_txt} (2o:{runner_txt})"
            cv2.putText(
                display,
                annotation,
                (x, max(62, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                color,
                2,
                cv2.LINE_AA,
            )

        p = analysis.primary
        if p is not None:
            cx_det, cy_det = round(p.cx), round(p.cy)
            cv2.line(display, (cx_img, cy_img), (cx_det, cy_det), (255, 210, 0), 1)
            cv2.circle(display, (cx_det, cy_det), 6, (0, 0, 255), -1)
            line1 = f"{p.label} | area={p.area_px2:.0f} px2 | ({p.cx:.0f},{p.cy:.0f})"
        else:
            line1 = "SIN MARCADOR"

        banner_h = 54 if status_text else 36
        if h >= banner_h and w > 0:
            overlay_bar = display[:banner_h, :]
            dark = np.zeros_like(overlay_bar)
            cv2.addWeighted(dark, 0.55, overlay_bar, 0.45, 0, dst=overlay_bar)

        cv2.putText(
            display,
            line1,
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        if status_text:
            cv2.putText(
                display,
                f"{status_text} | Plantillas={total_tpl}",
                (10, 46),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (200, 235, 255),
                1,
                cv2.LINE_AA,
            )
        return display
