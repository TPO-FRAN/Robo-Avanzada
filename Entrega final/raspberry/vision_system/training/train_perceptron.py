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

def train(data_path:Path,out_path:Path, allow_synthetic:bool=False):
    from sklearn.pipeline import Pipeline
    from sklearn.preprocessing import StandardScaler,RobustScaler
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
    if allow_synthetic:
        model=Pipeline([('scaler',RobustScaler()),('perceptron',Perceptron(penalty='l2',alpha=1e-4,eta0=.1,max_iter=3000,tol=1e-5,random_state=1))])
        # Explicitly distinguish an in-sample diagnostic from independent validation.
        # Augmentations of ONE original are correlated and never count as new sessions.
        model.fit(X,y)
        pred=model.predict(X)
        print('[SINTETICO] Exactitud sobre el MISMO dataset de entrenamiento:',round(accuracy_score(y,pred),4))
        print('[AVISO] Esta métrica NO estima exactitud real en terreno: fotos derivan de 1 fuente por clase.')
        print(classification_report(y,pred,zero_division=0))
    else:
        model=Pipeline([('scaler',StandardScaler()),('perceptron',Perceptron(max_iter=3000,tol=1e-4,random_state=42))])
        # Real validation by sessions remains the default, unchanged.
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
    p.add_argument('--allow-synthetic',action='store_true',help='Entrena con imágenes sintéticas de una fuente por clase; NO reporta validación real')
    a=p.parse_args();train(a.dataset,a.model,a.allow_synthetic)
