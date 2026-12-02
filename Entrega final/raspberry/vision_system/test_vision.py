"""Prueba SIN MOTORES, SIN UART y SIN abrir cámara fija.

python -m vision_system.test_vision --image foto.jpg --save-preview
python -m vision_system.test_vision --camera --save-preview --frames 30
"""
import argparse
from pathlib import Path
import cv2
from .camera_mobile import CamaraMovil
from .config import load_config
from .segmentation import orange_mask,marker_contours
from .features import extract_features,draw_overlay
from .classifier import ShapeClassifier


def process(frame,cfg,cls):
    mask=orange_mask(frame,cfg.hsv_min,cfg.hsv_max)
    candidates=marker_contours(mask,cfg.min_area,cfg.max_area_ratio)
    features=extract_features(candidates[0]) if candidates else None
    classification=cls.predict(features) if features else None
    preview=draw_overlay(frame,features,classification.label if classification else 'SIN MARCADOR')
    return features,classification,preview



def letterbox_to_resolution(frame, width: int, height: int):
    """Adapta una foto a la resolución del modelo SIN deformar la figura.

    Mantiene la relación de aspecto; las franjas grises no activan el HSV naranja.
    Solo se usa para --image, no modifica las cámaras ni los actuadores.
    """
    import numpy as np

    h, w = frame.shape[:2]
    if h <= 0 or w <= 0 or height <= 0 or width <= 0:
        raise ValueError('Resolución de imagen inválida')
    scale = min(width / w, height / h)
    target_w = max(1, min(width, round(w * scale)))
    target_h = max(1, min(height, round(h * scale)))
    if (target_w, target_h) == (w, h):
        resized = frame
    else:
        resized = cv2.resize(frame, (target_w, target_h),
                             interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    canvas = np.full((height, width, 3), 180, dtype=frame.dtype)
    x = (width - target_w) // 2
    y = (height - target_h) // 2
    canvas[y:y + target_h, x:x + target_w] = resized
    return canvas

def main():
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--image',type=Path,help='Imagen almacenada, NO abre cámaras')
    g.add_argument('--camera',action='store_true',help='Abre SOLO cámara móvil configurada')
    p.add_argument('--save-preview',action='store_true')
    p.add_argument('--frames',type=int,default=30)
    args=p.parse_args()
    try:
        cfg=load_config()
    except RuntimeError:
        if args.image is None:
            raise
        # Se puede probar una imagen sin configurar ninguna cámara, sin abrir dispositivos.
        from dataclasses import replace
        from .config import VisionConfig
        import json
        raw=json.loads((Path(__file__).resolve().parent/'config.json').read_text())
        raw['camera']['type']='usb'; raw['camera']['usb']='/dev/null'
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as d:
            temp=Path(d)/'config.json';temp.write_text(json.dumps(raw))
            cfg=load_config(temp)
    cls=ShapeClassifier()
    if args.image:
        frame=cv2.imread(str(args.image))
        if frame is None:
            raise SystemExit(f'No se pudo leer {args.image}')
        frame = letterbox_to_resolution(frame, cfg.width, cfg.height)
        print(f'[PRUEBA] Imagen ajustada sin deformar a {cfg.width}x{cfg.height}')
    else:
        with CamaraMovil(usb=cfg.usb,csi=cfg.csi,ancho=cfg.width,alto=cfg.height) as cam:
            frame=None
            for _ in range(max(1,args.frames)):
                frame=cam.leer()
    feature,pred,overlay=process(frame,cfg,cls)
    if feature:
        print(f'Figura: {pred.label} | Centroide: ({feature.cx:.1f},{feature.cy:.1f}) | Área px²: {feature.area_px2:.1f}')
        for i,v in enumerate(feature.hu,1):print(f'  Hu{i}: {v:.14g}')
    else:
        print('SIN MARCADOR: verifica rango HSV y área mínima en config.json')
    if args.save_preview:
        path=Path(__file__).resolve().parent/'pruebas_vision'/'PREVIEW.jpg'
        path.parent.mkdir(parents=True,exist_ok=True)
        cv2.imwrite(str(path),overlay)
        print(f'Vista previa: {path}')
    # No se usa imshow por defecto: funciona en SSH.

if __name__=='__main__':main()
