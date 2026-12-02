"""Guarda imagen real y CSV atómico en orden; la imagen es la fuente del timestamp."""
from datetime import datetime
from pathlib import Path
import uuid
import cv2

from .csv_logger import append_capture_csv

BASE=Path(__file__).resolve().parent


def save_capture(frame, acquired_at: datetime, features, classification, telemetry,
                 *, folder:Path=BASE/'capturas', csv_path:Path=BASE/'resultados.csv',
                 jpeg_quality:int=95) -> tuple[Path,dict]:
    if acquired_at.tzinfo is None:
        raise ValueError('El timestamp de adquisición debe llevar zona horaria')
    folder=Path(folder); folder.mkdir(parents=True,exist_ok=True)
    id_value=f'CAP_{acquired_at:%Y%m%d_%H%M%S_%f}_{uuid.uuid4().hex[:6]}'
    path=folder/(id_value+'.jpg')
    temp=folder/(id_value+'.tmp.jpg')
    if not cv2.imwrite(str(temp),frame,[cv2.IMWRITE_JPEG_QUALITY,jpeg_quality]):
        raise IOError('No se pudo escribir fotografía')
    temp.replace(path)
    if classification is None or not classification.has_model:
        label='SIN_MODELO'
        score=''
    else:
        label=classification.label
        score='' if classification.score is None else f'{classification.score:.6g}'
    row={
        'capture_id':id_value,
        'timestamp':acquired_at.isoformat(timespec='milliseconds'),
        'figura':label,
        'clasificacion_score':score,
        'centroide_x':round(features.cx,2),'centroide_y':round(features.cy,2),
        'area_px2':round(features.area_px2,2),
        **{f'hu_{i}':f'{v:.15g}' for i,v in enumerate(features.hu,start=1)},
        'imu_yaw_deg':telemetry.yaw_deg,
        'ultrasonico_1_cm':telemetry.us1_cm,
        'ultrasonico_2_cm':telemetry.us2_cm,
        'temperatura_c': '' if telemetry.temperature_c is None else round(telemetry.temperature_c,2),
        'ldr_pct': '' if telemetry.ldr_pct is None else round(telemetry.ldr_pct,2),
        'estado_ajuste':'LISTO',
        'imagen_path':(Path('capturas')/path.name).as_posix()
    }
    try:
        append_capture_csv(csv_path,row)
    except Exception:
        # Sin registro coherente, retirar imagen para no dejar huérfana.
        path.unlink(missing_ok=True)
        raise
    return path,row
