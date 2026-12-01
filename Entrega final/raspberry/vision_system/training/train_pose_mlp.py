"""Entrenamiento opcional MLP 2 capas sobre maniobras validadas, sin mover motores.

CSV de entrenamiento requerido (se registrará en etapa avanzada):
 hu_1,...,hu_7,area_px2,error_x_px,error_y_px,delta_base_deg,delta_codo_deg
"""
import argparse,csv
from pathlib import Path
import numpy as np
from ..features import transform_eight

ROOT=Path(__file__).resolve().parents[1]
INPUTS=[f'hu_{i}' for i in range(1,8)]+['area_px2','error_x_px','error_y_px']
OUTPUTS=['delta_base_deg','delta_codo_deg']

def train(path:Path,output:Path):
    from sklearn.neural_network import MLPRegressor
    from sklearn.pipeline import Pipeline
    from sklearn.preprocessing import StandardScaler
    import joblib
    with path.open(newline='',encoding='utf-8') as f: rows=list(csv.DictReader(f))
    if len(rows)<100:raise ValueError('La MLP necesita suficientes ejemplos de maniobras reales; mínimo 100')
    X=np.array([[float(r[c]) for c in INPUTS] for r in rows],dtype=float)
    X[:,:8]=transform_eight(X[:,:8])
    y=np.array([[float(r[c]) for c in OUTPUTS] for r in rows],dtype=float)
    model=Pipeline([('scale',StandardScaler()),('mlp',MLPRegressor(hidden_layer_sizes=(32,16),max_iter=2000,random_state=42))])
    model.fit(X,y)
    output.parent.mkdir(parents=True,exist_ok=True)
    joblib.dump(model,output)
    print(f'MLP guardada (NO conectada automáticamente a actuadores): {output}')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('data',type=Path)
    p.add_argument('--out',type=Path,default=ROOT/'models'/'pose_mlp.joblib')
    a=p.parse_args();train(a.data,a.out)
