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


def draw_overlay(frame: np.ndarray, detected: MarkerFeatures | None, label: str='NO IDENTIFICADO') -> np.ndarray:
    img=frame.copy()
    h,w=img.shape[:2]
    cv2.drawMarker(img,(w//2,h//2),(0,255,0),cv2.MARKER_CROSS,24,2)
    if detected:
        cv2.drawContours(img,[detected.contour],-1,(0,255,0),2)
        cv2.circle(img,(round(detected.cx),round(detected.cy)),6,(0,0,255),-1)
        cv2.putText(img,f'{label} | area={detected.area_px2:.0f} px2',
                    (12,28),cv2.FONT_HERSHEY_SIMPLEX,0.65,(255,255,255),2)
    return img
