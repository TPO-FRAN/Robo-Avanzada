#!/usr/bin/env python3
"""Prueba independiente de detección de figuras naranjas.

Mejoras: múltiples plantillas por clase, momentos de Hu + descriptores
geométricos, estabilización temporal y captura de plantillas desde cámara.
No se comunica con Arduino, rover_server ni rover_client.
"""
import argparse
from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import time

import cv2
import numpy as np

BASE = Path(__file__).resolve().parent
LABELS = {
    "square": "Cuadrado",
    "triangle": "Triangulo",
    "irregular_1": "Irregular 1",
    "irregular_2": "Irregular 2",
}
WINDOW = "Vision Rover - Prueba independiente"
MASK_WINDOW = "Mascara naranja (HSV)"
DEFAULT_HSV_LOW = (7, 85, 155)
DEFAULT_HSV_HIGH = (18, 255, 255)


@dataclass
class Reference:
    name: str
    contour: np.ndarray
    features: np.ndarray
    path: Path


@dataclass
class Detection:
    contour: np.ndarray
    rect: tuple
    area: float
    label: str | None
    score: float
    runner_up: float
    template: str


@dataclass
class Track:
    track_id: int
    rect: tuple
    history: deque = field(default_factory=lambda: deque(maxlen=7))
    missed: int = 0
    label: str | None = None
    detection: Detection | None = None


def geometry_features(cnt):
    """Rasgos aproximadamente invariantes a escala y rotación."""
    area = max(cv2.contourArea(cnt), 1.)
    perimeter = max(cv2.arcLength(cnt, True), 1.)
    hull = cv2.convexHull(cnt)
    hull_area = max(cv2.contourArea(hull), 1.)
    rr = cv2.minAreaRect(cnt)
    side1, side2 = rr[1]
    rectangle_area = max(side1 * side2, 1.)
    rectangularity = min(1., area / rectangle_area)
    side_ratio = min(side1, side2) / max(side1, side2, 1.)
    solidity = min(1., area / hull_area)
    circularity = min(1., 4 * np.pi * area / (perimeter * perimeter))
    # ApproxPolyDP proporciona una señal adicional (menor peso) para esquinas.
    poly = cv2.approxPolyDP(cnt, .025 * perimeter, True)
    vertices = min(len(poly), 16) / 16.
    return np.array([solidity, rectangularity, side_ratio, circularity, vertices], dtype=np.float64)


def extract_contours(mask, min_area):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [cnt for cnt in sorted(contours, key=cv2.contourArea, reverse=True)
            if cv2.contourArea(cnt) >= min_area]


def load_templates(folder):
    """Acepta legacy NAME.png y nuevas NAME/*.png, con varias muestras."""
    refs = {name: [] for name in LABELS}
    for name in LABELS:
        paths = ([folder / f"{name}.png"] if (folder / f"{name}.png").exists() else [])
        paths += sorted((folder / name).glob('*.png'))
        for path in paths:
            # np.fromfile admite rutas Unicode de Windows (incluyendo acentos).
            # cv2.imdecode interpreta los bytes sin volver a abrir la ruta.
            try:
                data = np.fromfile(str(path), dtype=np.uint8)
                img = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if data.size else None
            except (OSError, ValueError) as exc:
                print(f"[AVISO] No se pudo leer {path}: {exc}")
                continue
            if img is None:
                print(f"[AVISO] Imagen inválida o ilegible: {path}")
                continue
            _, binary = cv2.threshold(img, 127, 255, cv2.THRESH_BINARY)
            contours = extract_contours(binary, 100)
            if contours:
                cnt = contours[0]
                refs[name].append(Reference(name, cnt, geometry_features(cnt), path))
        print(f"[PLANTILLAS] {LABELS[name]}: {len(refs[name])}")
    return refs


def segment(frame, low, high, kernel_size):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.asarray(low, np.uint8), np.asarray(high, np.uint8))
    # Kernel pequeño por defecto para preservar detalles de siluetas irregulares.
    if kernel_size > 1:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def match_contour(cnt, refs, hu_weight, geo_weight, threshold, margin):
    feats = geometry_features(cnt)
    # Escalas de normalización por atributo para que los términos sean comparables.
    # Valores iniciales heurísticos, NO calibrados estadísticamente.
    scales = np.array([.16, .22, .35, .25, .25])
    weights = np.array([1.5, 1.7, .6, 1., .5])
    scores = []
    for name, samples in refs.items():
        if not samples:
            continue
        sample_scores = []
        for ref in samples:
            hu = cv2.matchShapes(cnt, ref.contour, cv2.CONTOURS_MATCH_I1, 0.)
            # MatchShapes tiene valores muy dispares en contornos poco robustos.
            hu_cost = min(float(hu), 1.0) / .15
            geo_cost = float(np.average(np.abs(feats - ref.features) / scales, weights=weights))
            cost = hu_weight * hu_cost + geo_weight * geo_cost
            sample_scores.append((cost, str(ref.path)))
        # La mejor muestra por clase tolera distintas perspectivas/orientaciones.
        best = min(sample_scores, key=lambda item: item[0])
        scores.append((best[0], name, best[1]))
    scores.sort()
    if not scores:
        return None, float('inf'), float('inf'), ''
    best, name, path = scores[0]
    runner_up = scores[1][0] if len(scores) > 1 else float('inf')
    accepted = best <= threshold and runner_up - best >= margin
    return (name if accepted else None), best, runner_up, path


def bbox_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = max(ax, bx), max(ay, by)
    x2, y2 = min(ax+aw, bx+bw), min(ay+ah, by+bh)
    intersection = max(0, x2-x1) * max(0, y2-y1)
    union = aw*ah + bw*bh - intersection
    return intersection / union if union else 0.


class TemporalTracker:
    def __init__(self, history=7, min_votes=3, max_missing=5):
        self.tracks = []
        self.next_id = 0
        self.history = history
        self.min_votes = min_votes
        self.max_missing = max_missing

    def update(self, detections):
        unmatched = set(range(len(detections)))
        # Greedy por IoU; suficiente para pocas figuras bien separadas.
        pairs = sorted(((bbox_iou(t.rect, d.rect), ti, di)
                        for ti, t in enumerate(self.tracks)
                        for di, d in enumerate(detections)), reverse=True)
        used_tracks = set()
        for iou, ti, di in pairs:
            if iou < .18 or ti in used_tracks or di not in unmatched:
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
                pass  # Histeresis breve: no oscilar por un frame fallido.
            else:
                t.label = None
        return self.tracks


def save_template(cnt, name, folder):
    x, y, w, h = cv2.boundingRect(cnt)
    pad = max(10, int(.12 * max(w, h)))
    binary = np.zeros((h+2*pad, w+2*pad), np.uint8)
    shifted = cnt.copy()
    shifted[:, 0, 0] -= x-pad
    shifted[:, 0, 1] -= y-pad
    cv2.drawContours(binary, [shifted], -1, 255, thickness=cv2.FILLED)
    target_dir = folder / name
    target_dir.mkdir(parents=True, exist_ok=True)
    path = target_dir / f"camera_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
    if not cv2.imwrite(str(path), binary):
        raise OSError(f"No se pudo escribir {path}")
    return path


def main():
    parser = argparse.ArgumentParser(description="Detección y calibración independiente de figuras naranjas")
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--backend', choices=('auto','v4l2','dshow'), default='auto')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--templates', type=Path, default=BASE / 'shape_templates')
    parser.add_argument('--min-area', type=int, default=1200)
    parser.add_argument('--kernel', type=int, choices=(1,3,5,7), default=3)
    parser.add_argument('--hu-weight', type=float, default=.45)
    parser.add_argument('--geo-weight', type=float, default=.55)
    parser.add_argument('--threshold', type=float, default=1.30,
                        help='Umbral sobre el puntaje combinado (menor = más estricto)')
    parser.add_argument('--margin', type=float, default=.08,
                        help='Separación mínima entre las dos mejores clases')
    parser.add_argument('--history', type=int, default=7)
    parser.add_argument('--min-votes', type=int, default=3)
    args = parser.parse_args()
    if args.min_area <= 0 or args.history < 1 or not (1 <= args.min_votes <= args.history):
        parser.error('min-area/history/min-votes fuera de rango')
    if min(args.hu_weight, args.geo_weight, args.threshold, args.margin) < 0:
        parser.error('pesos y umbrales deben ser no negativos')
    if args.hu_weight + args.geo_weight <= 0:
        parser.error('al menos un peso debe ser mayor que cero')

    refs = load_templates(args.templates)
    if not any(refs.values()):
        parser.error(f'No se encontraron plantillas válidas en {args.templates}')
    backend = {'auto': cv2.CAP_ANY, 'v4l2': cv2.CAP_V4L2, 'dshow': cv2.CAP_DSHOW}[args.backend]
    cap = cv2.VideoCapture(args.camera, backend)
    if not cap.isOpened():
        parser.error(f'No se pudo abrir cámara {args.camera}; prueba --camera 1')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.namedWindow(MASK_WINDOW, cv2.WINDOW_NORMAL)
    cv2.createTrackbar('H minimo', MASK_WINDOW, DEFAULT_HSV_LOW[0], 179, lambda _x: None)
    cv2.createTrackbar('H maximo', MASK_WINDOW, DEFAULT_HSV_HIGH[0], 179, lambda _x: None)
    cv2.createTrackbar('S minimo', MASK_WINDOW, DEFAULT_HSV_LOW[1], 255, lambda _x: None)
    cv2.createTrackbar('V minimo', MASK_WINDOW, DEFAULT_HSV_LOW[2], 255, lambda _x: None)
    tracker = TemporalTracker(args.history, args.min_votes)
    print('[TECLAS] 1: cuadrado | 2: triangulo | 3: irregular 1 | 4: irregular 2')
    print('[TECLAS] La plantilla se extrae de la REGION NARANJA MAS GRANDE de ese frame')
    print('[TECLAS] R: recargar plantillas | S: foto | Q/ESC: salir')
    print('[AVISO] Para calibrar, muestra una sola figura y luego pulsa su numero')
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print('[AVISO] No se recibió imagen de la cámara')
                break
            h1 = cv2.getTrackbarPos('H minimo', MASK_WINDOW)
            h2 = cv2.getTrackbarPos('H maximo', MASK_WINDOW)
            low = (min(h1,h2), cv2.getTrackbarPos('S minimo', MASK_WINDOW),
                   cv2.getTrackbarPos('V minimo', MASK_WINDOW))
            high = (max(h1,h2), 255, 255)
            mask = segment(frame, low, high, args.kernel)
            contours = extract_contours(mask, args.min_area)
            detections = []
            for cnt in contours:
                name, score, runner_up, template = match_contour(
                    cnt, refs, args.hu_weight, args.geo_weight, args.threshold, args.margin)
                detections.append(Detection(cnt, cv2.boundingRect(cnt), cv2.contourArea(cnt),
                                            name, score, runner_up, template))
            tracks = tracker.update(detections)
            display = frame.copy()
            for t in tracks:
                if t.detection is None:
                    continue  # no dibujar contornos viejos sobre otro frame
                d = t.detection
                valid = t.label is not None
                color = (0, 220, 0) if valid else (0, 0, 255)
                x,y,w,h = d.rect
                cv2.drawContours(display, [d.contour], -1, color, 2)
                cv2.rectangle(display, (x,y),(x+w,y+h),color,1)
                label = LABELS.get(t.label, 'Sin identificar') if valid else 'Sin identificar'
                annotation = f'{label} | {d.score:.2f} (2o:{d.runner_up:.2f})'
                cv2.putText(display, annotation, (x, max(40,y-8)),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, color, 2, cv2.LINE_AA)
            cv2.putText(display, '1-4: guardar plantilla | R: recargar | S: foto | Q: salir',
                        (7, 22), cv2.FONT_HERSHEY_SIMPLEX, .45, (255,255,255), 2, cv2.LINE_AA)
            cv2.imshow(WINDOW, display)
            cv2.imshow(MASK_WINDOW, mask)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord('q')):
                break
            if key in (ord('1'),ord('2'),ord('3'),ord('4')):
                label_name = list(LABELS)[key-ord('1')]
                if not contours:
                    print('[CALIBRACION] No hay ninguna figura naranja suficientemente grande')
                else:
                    try:
                        path = save_template(contours[0], label_name, args.templates)
                        refs = load_templates(args.templates)
                        tracker = TemporalTracker(args.history, args.min_votes)
                        print(f'[CALIBRACION] Plantilla {LABELS[label_name]} guardada en {path}')
                    except OSError as exc:
                        print(f'[ERROR] {exc}')
            elif key == ord('r'):
                refs = load_templates(args.templates)
                tracker = TemporalTracker(args.history, args.min_votes)
                print('[CALIBRACION] Plantillas recargadas')
            elif key == ord('s'):
                dest = BASE / 'capturas_prueba'
                dest.mkdir(parents=True, exist_ok=True)
                path = dest / f'vision_{datetime.now():%Y%m%d_%H%M%S_%f}.jpg'
                if cv2.imwrite(str(path), display):
                    print(f'[FOTO] {path}')
    finally:
        cap.release()
        cv2.destroyAllWindows()
        print('[VISION] Cámara liberada')


if __name__ == '__main__':
    main()
