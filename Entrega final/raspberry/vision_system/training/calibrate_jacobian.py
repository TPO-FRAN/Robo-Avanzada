"""Calcula Jacobiano visual sin controlar ningún servo.

CSV: base_deg,codo_deg,cx,cy de al menos 4 observaciones con webcam y brazo quieto.
La calibración es válida sólo cerca de esa pose, dada la perspectiva/no linealidad.
"""
import argparse,csv
from pathlib import Path
import numpy as np

def run(file:Path):
    with file.open(newline='',encoding='utf-8') as f:rows=list(csv.DictReader(f))
    if len(rows)<4:raise ValueError('Se requieren por lo menos cuatro observaciones')
    x=np.array([[float(r['base_deg']),float(r['codo_deg']),1.] for r in rows])
    y=np.array([[float(r['cx']),float(r['cy'])] for r in rows])
    coefficients,_,rank,_=np.linalg.lstsq(x,y,rcond=None)
    if rank<3:raise ValueError('Variaciones del brazo insuficientes para calibración')
    J=coefficients[:2,:].T
    if np.linalg.cond(J)>100:raise ValueError('Jacobiano singular o poco confiable')
    print('jacobian_px_per_degree =',J.tolist())
    print('Error RMS (px) =',float(np.sqrt(np.mean((x@coefficients-y)**2))))
    print('Revisa signos y prueba movimientos pequeños ANTES de habilitar adjust.enabled')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('csv',type=Path)
    a=p.parse_args();run(a.csv)
