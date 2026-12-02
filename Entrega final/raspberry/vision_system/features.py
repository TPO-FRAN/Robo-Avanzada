"""ÚNICAS 8 entradas del perceptrón: Hu1..Hu7 y área (px²)."""
from dataclasses import dataclass
import cv2
import numpy as np

@dataclass(frozen=True)
class MarkerFeatures:
    cx: float
    cy: float
    area_px2: float
    hu: tuple[float,...]
    contour: np.ndarray

    @property
    def raw_eight(self) -> np.ndarray:
        return np.array((*self.hu,self.area_px2),dtype=np.float64)

    @property
    def model_eight(self) -> np.ndarray:
        return transform_eight(self.raw_eight)


def transform_eight(raw: np.ndarray) -> np.ndarray:
    """Transformación Hu logarítmica con signo; área sin transformar (StandardScaler después)."""
    x=np.asarray(raw,dtype=np.float64).copy()
    if x.shape[-1]!=8:
        raise ValueError('La entrada debe tener exactamente 8 características')
    hu=x[..., :7]
    x[..., :7] = -np.sign(hu)*np.log10(np.maximum(np.abs(hu),1e-30))
    return x


def extract_features(contour: np.ndarray) -> MarkerFeatures | None:
    m=cv2.moments(contour)
    if abs(m['m00']) < 1e-12:
        return None
    area=float(cv2.contourArea(contour))
    if area<=0:
        return None
    hu=cv2.HuMoments(m).ravel()
    return MarkerFeatures(cx=float(m['m10']/m['m00']),cy=float(m['m01']/m['m00']),
                          area_px2=area,hu=tuple(float(x) for x in hu),contour=contour)


def draw_overlay(
    frame: np.ndarray,
    detected: MarkerFeatures | None,
    label: str = 'NO IDENTIFICADO',
    *,
    tolerance_xy: tuple[int, int] | None = None,
    status_text: str | None = None,
    centered: bool = False,
) -> np.ndarray:
    """Dibuja overlay de visión sobre una copia del frame sin mutar la imagen original."""
    img = frame.copy()
    h, w = img.shape[:2]
    cx_img, cy_img = w // 2, h // 2

    if tolerance_xy is not None:
        tx, ty = int(tolerance_xy[0]), int(tolerance_xy[1])
        if tx > 0 and ty > 0:
            box_color = (0, 220, 100) if (detected is not None and centered) else (0, 215, 255)
            cv2.rectangle(
                img,
                (max(0, cx_img - tx), max(0, cy_img - ty)),
                (min(w - 1, cx_img + tx), min(h - 1, cy_img + ty)),
                box_color,
                2,
            )

    cv2.drawMarker(img, (cx_img, cy_img), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)

    if detected is not None:
        cx_det, cy_det = round(detected.cx), round(detected.cy)
        cv2.drawContours(img, [detected.contour], -1, (0, 255, 0), 2)
        cv2.line(img, (cx_img, cy_img), (cx_det, cy_det), (255, 210, 0), 1)
        cv2.circle(img, (cx_det, cy_det), 6, (0, 0, 255), -1)
        line1 = f'{label} | area={detected.area_px2:.0f} px2 | ({detected.cx:.0f},{detected.cy:.0f})'
    else:
        line1 = str(label)

    banner_h = 54 if status_text else 36
    if h >= banner_h and w > 0:
        overlay_bar = img[:banner_h, :]
        dark = np.zeros_like(overlay_bar)
        cv2.addWeighted(dark, 0.55, overlay_bar, 0.45, 0, dst=overlay_bar)

    cv2.putText(img, line1, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2)
    if status_text:
        cv2.putText(img, str(status_text), (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 235, 255), 1)
    return img
