"""Recolectar fotografías etiquetadas SOLO desde cámara móvil.

Ejemplos (desde Entrega final/raspberry):
 python -m vision_system.dataset_capture --figura circulo --sesion sesion01
 python -m vision_system.dataset_capture --figura triangulo --sesion sesion02 --headless --count 20

Modo ventana: 's' guarda solamente si se detecta marcador, 'q' sale.
Modo headless: guarda --count fotos detectadas con intervalo mínimo, sin abrir GUI.
"""
import argparse
from datetime import datetime
from pathlib import Path
import re
import time
import cv2
from .camera_mobile import CamaraMovil
from .config import load_config
from .segmentation import orange_mask,marker_contours
from .features import extract_features,draw_overlay

ROOT=Path(__file__).resolve().parent

def safe_name(s):
    if not re.fullmatch(r'[a-zA-Z0-9-]{2,32}',s):
        raise ValueError('Nombre inválido: usa letras, números y guiones, 2 a 32 caracteres')
    return s.lower()

def run():
    p=argparse.ArgumentParser(description='Dataset de fotos de marcador naranja; no mueve el brazo')
    p.add_argument('--figura',required=True,help='Etiqueta real del marcador, ej. circulo')
    p.add_argument('--sesion',required=True,help='Identificador único, ej. sesion01')
    p.add_argument('--headless',action='store_true',help='Sin ventana, para SSH')
    p.add_argument('--count',type=int,default=20,help='Cantidad para modo headless')
    p.add_argument('--intervalo',type=float,default=0.8,help='Segundos mínimos entre fotografías')
    p.add_argument('--allow-blank',action='store_true',help='Permitir imágenes sin contorno validado (NO recomendado)')
    a=p.parse_args()
    label=safe_name(a.figura);session=safe_name(a.sesion)
    if a.intervalo<0.2 or a.count<1:raise ValueError('Intervalo >= 0.2 s y count >=1')
    cfg=load_config()
    output=ROOT/'dataset'/'originales'/label; output.mkdir(parents=True,exist_ok=True)
    print('[DATASET] Cámara MÓVIL solamente. No se acciona ningún servo.')
    print(f'[DATASET] Figura={label} sesion={session}, destino={output}')
    print('[DATASET] Cambia inclinación, luz y distancia entre sesiones. Solo guarda la figura indicada.')
    n=0;last=0.0;start=time.monotonic()
    with CamaraMovil(usb=cfg.usb,csi=cfg.csi,ancho=cfg.width,alto=cfg.height) as cam:
        try:
            while True:
                frame=cam.leer()
                candidates=marker_contours(orange_mask(frame,cfg.hsv_min,cfg.hsv_max),cfg.min_area,cfg.max_area_ratio)
                feat=extract_features(candidates[0]) if candidates else None
                preview=draw_overlay(frame,feat,label if feat else 'SIN MARCADOR')
                if a.headless:
                    should_save=bool(feat or a.allow_blank) and (time.monotonic()-last>=a.intervalo)
                else:
                    cv2.imshow('DATASET CAMARA MOVIL | S guardar | Q salir',preview)
                    key=cv2.waitKey(1)&0xff
                    if key in (ord('q'),27):break
                    should_save=key==ord('s')
                if should_save:
                    if not feat and not a.allow_blank:
                        print('[OMITIDA] No se detectó marcador, ajusta HSV o encuadre')
                        continue
                    stamp=datetime.now().astimezone().strftime('%Y%m%dT%H%M%S_%f')
                    fname=f'{session}_{stamp}.jpg'
                    target=output/fname
                    if not cv2.imwrite(str(target),frame,[cv2.IMWRITE_JPEG_QUALITY,95]):
                        raise RuntimeError(f'No se pudo guardar foto {target}')
                    n+=1;last=time.monotonic()
                    print(f'[FOTO {n}] {target.relative_to(ROOT)} | area={feat.area_px2:.0f} px2' if feat else f'[FOTO {n}] {target.relative_to(ROOT)} (sin detección)')
                if a.headless and n>=a.count:break
                if time.monotonic()-start>900:
                    raise TimeoutError('Límite de 15 minutos de sesión; inicia otra sesión')
        finally:
            if not a.headless:cv2.destroyAllWindows()
    print(f'[OK] {n} imágenes recolectadas. Entrena cuando tengas varias sesiones por cada figura.')
if __name__=='__main__':run()
