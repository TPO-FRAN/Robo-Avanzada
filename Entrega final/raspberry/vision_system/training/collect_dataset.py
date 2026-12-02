"""Crea CSV 8-entradas desde carpetas de imágenes etiquetadas.

Estructura:
 dataset/originales/circulo/foto1.jpg
 dataset/originales/triangulo/foto2.jpg
 etc.

Ejecutar desde raspberry:
 python -m vision_system.training.collect_dataset
"""
import argparse
import csv
from pathlib import Path
import cv2
from ..config import load_config
from ..segmentation import orange_mask,marker_contours
from ..features import extract_features

ROOT=Path(__file__).resolve().parents[1]
FEATURE_NAMES=[f'hu_{i}' for i in range(1,8)]+['area_px2']

def run(root:Path,out:Path):
    try:
        cfg=load_config()
    except RuntimeError:
        import json
        from tempfile import TemporaryDirectory
        d=json.loads((ROOT/'config.json').read_text())
        d['camera']['type']='usb';d['camera']['usb']='/dev/null'
        with TemporaryDirectory() as folder:
            pp=Path(folder)/'cfg.json';pp.write_text(json.dumps(d))
            cfg=load_config(pp)
    rows=[]
    for image_path in sorted(root.glob('*/*')):
        if image_path.suffix.lower() not in ('.jpg','.jpeg','.png','.bmp'):
            continue
        label=image_path.parent.name
        img=cv2.imread(str(image_path))
        if img is None:continue
        mask=orange_mask(img,cfg.hsv_min,cfg.hsv_max)
        contour=marker_contours(mask,cfg.min_area,cfg.max_area_ratio)
        feat=extract_features(contour[0]) if contour else None
        if feat is None:
            print(f'[OMITIDA] No se detectó marcador: {image_path}')
            continue
        # Cada subcarpeta de sesión diferente debería llamarse nombre_figura_sesionxx,
        # o registra session_id explícito en el dataset para separar sesiones.
        try:
            image_ref=image_path.resolve().relative_to(ROOT.resolve()).as_posix()
        except ValueError:
            image_ref=image_path.as_posix()
        row={'label':label,'session_id':image_path.stem.split('_')[0], 'image_path':image_ref}
        row.update({k:f'{v:.16g}' for k,v in zip(FEATURE_NAMES,feat.raw_eight)})
        rows.append(row)
    out.parent.mkdir(parents=True,exist_ok=True)
    with out.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=['label','session_id','image_path']+FEATURE_NAMES)
        w.writeheader();w.writerows(rows)
    print(f'[DATASET] {len(rows)} registros -> {out}')

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--images',type=Path,default=ROOT/'dataset'/'originales')
    p.add_argument('--output',type=Path,default=ROOT/'dataset'/'etiquetas.csv')
    a=p.parse_args()
    run(a.images,a.output)
