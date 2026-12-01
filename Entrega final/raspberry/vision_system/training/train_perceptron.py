"""Entrena Perceptron(7 Hu + área), sin features adicionales y sin YOLO.

Uso: python -m vision_system.training.train_perceptron
"""
import argparse
import csv
from pathlib import Path
import numpy as np
from ..features import transform_eight

ROOT=Path(__file__).resolve().parents[1]
COLS=[f'hu_{i}' for i in range(1,8)]+['area_px2']

def train(data_path:Path,out_path:Path):
    from sklearn.pipeline import Pipeline
    from sklearn.preprocessing import StandardScaler
    from sklearn.linear_model import Perceptron
    from sklearn.metrics import classification_report,accuracy_score
    from sklearn.model_selection import train_test_split,GroupShuffleSplit
    import joblib
    with data_path.open(newline='',encoding='utf-8') as f:
        rows=list(csv.DictReader(f))
    if len(rows)<10:
        raise ValueError('Mínimo 10 muestras; recolecta muchas más para datos confiables')
    y=np.array([r['label'] for r in rows])
    if len(set(y))<2:
        raise ValueError('Perceptrón necesita al menos 2 clases')
    raw=np.array([[float(r[c]) for c in COLS] for r in rows])
    X=transform_eight(raw)
    # Separar por sesión (nunca mezclar fotografías de una sesión entre sets).
    sessions=np.array([r.get('session_id','') for r in rows])
    rng=np.random.default_rng(42)
    test_mask=np.zeros(len(rows),dtype=bool)
    for label in sorted(set(y)):
        available=np.unique(sessions[y==label])
        if len(available)<2:
            raise ValueError(f'Clase {label}: se requieren fotos en al menos 2 sesiones distintas')
        held_out=available[int(rng.integers(len(available)))]
        test_mask |= (y==label)&(sessions==held_out)
    tr=np.flatnonzero(~test_mask);te=np.flatnonzero(test_mask)
    if not len(tr) or not len(te):
        raise ValueError('No hay registros suficientes para separación por sesiones')
    model=Pipeline([('scaler',StandardScaler()),('perceptron',Perceptron(max_iter=3000,tol=1e-4,random_state=42))])
    model.fit(X[tr],y[tr])
    pred=model.predict(X[te])
    print('Exactitud de validación por sesiones:',round(accuracy_score(y[te],pred),4))
    print(classification_report(y[te],pred,zero_division=0))
    out_path.parent.mkdir(parents=True,exist_ok=True)
    joblib.dump(model,out_path)
    print(f'[OK] Perceptrón guardado en {out_path}')

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--dataset',type=Path,default=ROOT/'dataset'/'etiquetas.csv')
    p.add_argument('--model',type=Path,default=ROOT/'models'/'perceptron.joblib')
    a=p.parse_args();train(a.dataset,a.model)
