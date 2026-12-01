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
