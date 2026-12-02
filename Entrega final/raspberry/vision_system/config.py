"""Configuración segura; la cámara fija nunca se identifica ni se abre."""
from dataclasses import dataclass
import json
from pathlib import Path

BASE = Path(__file__).resolve().parent
CONFIG_PATH = BASE / 'config.json'

@dataclass(frozen=True)
class VisionConfig:
    source: str
    usb: int | str | None
    csi: int | None
    width: int
    height: int
    hsv_min: tuple[int,int,int]
    hsv_max: tuple[int,int,int]
    min_area: float
    max_area_ratio: float
    tolerance_x: int
    tolerance_y: int
    stable_frames: int
    max_adjust_seconds: float
    max_frame_age_seconds: float
    jpeg_quality: int
    adjust_enabled: bool
    jacobian: tuple[tuple[float,float],tuple[float,float]] | None
    servo_limits: tuple[tuple[int,int],tuple[int,int]]
    servo_step_max: float
    servo_gain: float
    servo_settle_s: float
    max_target_jump_px: int
    require_model_for_capture: bool


def read_configured_camera(path: Path = CONFIG_PATH) -> tuple[int | str | None, int | None]:
    """Lee únicamente la fuente de cámara móvil configurada en config.json, sin fallar si es 'unset'."""
    try:
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        camera = d.get('camera', {})
    except Exception:
        return None, None
    src = str(camera.get('type', '')).lower()
    if src == 'usb' and camera.get('usb') is not None:
        return camera['usb'], None
    if src == 'csi' and camera.get('csi') is not None:
        try:
            return None, int(camera['csi'])
        except (TypeError, ValueError):
            return None, None
    return None, None


def load_config(
    path: Path = CONFIG_PATH,
    *,
    camera_override: tuple[str, int | str] | None = None,
) -> VisionConfig:
    d = json.loads(Path(path).read_text(encoding='utf-8'))
    camera = d['camera']
    if camera_override is not None:
        src = str(camera_override[0]).lower()
        dev = camera_override[1]
        if src not in ('usb', 'csi') or dev is None:
            raise ValueError('camera_override debe ser ("usb", ruta/indice) o ("csi", indice)')
        usb = dev if src == 'usb' else None
        csi = int(dev) if src == 'csi' else None
    else:
        src = camera['type'].lower()
        if src not in ('usb','csi','unset'):
            raise ValueError('camera.type debe ser usb, csi o unset')
        if src == 'unset':
            raise RuntimeError('Configura cámara móvil en vision_system/config.json (no se selecciona cámara por defecto)')
        usb = camera.get('usb') if src=='usb' else None
        csi = camera.get('csi') if src=='csi' else None
    if (usb is None) == (csi is None):
        raise ValueError('Indica EXCLUSIVAMENTE la cámara móvil USB o CSI')
    j = d['adjust']['jacobian_px_per_degree']
    if j is not None:
        if len(j)!=2 or any(len(x)!=2 for x in j):
            raise ValueError('Jacobian debe ser matriz 2x2')
        j = tuple(tuple(float(z) for z in r) for r in j)
    limits=d['adjust']['servo_limits']
    if len(limits)!=2 or any(len(x)!=2 for x in limits):
        raise ValueError('servo_limits debe contener 2 pares [min,max]')
    out=VisionConfig(
        source=src,usb=usb,csi=csi,width=int(camera['width']),height=int(camera['height']),
        hsv_min=tuple(d['segmentation']['hsv_min']),hsv_max=tuple(d['segmentation']['hsv_max']),
        min_area=float(d['segmentation']['min_area_px2']),
        max_area_ratio=float(d['segmentation']['max_area_ratio']),
        tolerance_x=int(d['adjust']['tolerance_x_px']),tolerance_y=int(d['adjust']['tolerance_y_px']),
        stable_frames=int(d['adjust']['stable_frames']),
        max_adjust_seconds=float(d['adjust']['timeout_s']),
        max_frame_age_seconds=float(d['capture']['max_frame_age_s']),
        jpeg_quality=int(d['capture']['jpeg_quality']),
        adjust_enabled=bool(d['adjust']['enabled']),jacobian=j,
        servo_limits=tuple((int(a),int(b)) for a,b in limits),
        servo_step_max=float(d['adjust']['max_servo_step_deg']),
        servo_gain=float(d['adjust']['gain']),
        servo_settle_s=float(d['adjust']['settle_s']),
        max_target_jump_px=int(d['adjust']['max_target_jump_px']),
        require_model_for_capture=bool(d['capture']['require_trained_classifier'])
    )
    if out.width<=0 or out.height<=0 or out.min_area<=0 or out.stable_frames<1:
        raise ValueError('Parámetros de cámara/segmentación/estabilidad inválidos')
    if not (0.0 < out.max_area_ratio <= 1.0):
        raise ValueError('max_area_ratio debe estar entre 0 y 1')
    if out.adjust_enabled and j is None:
        raise ValueError('Ajuste habilitado sin Jacobiano calibrado: desactívalo o calibra primero')
    return out
