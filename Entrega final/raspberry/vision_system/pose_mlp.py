"""Modelo de pose opcional. Nunca habilita por sí solo movimientos físicos."""
from pathlib import Path
import numpy as np

DEFAULT_PATH=Path(__file__).resolve().parent/'models'/'pose_mlp.joblib'
class PoseMLP:
    def __init__(self,path:Path=DEFAULT_PATH):
        self.path=Path(path)
        self.model=None
        if self.path.exists():
            import joblib
            self.model=joblib.load(self.path)

    def predict_delta(self,vector):
        if self.model is None:
            raise RuntimeError('MLP sin entrenar; usar controlador visual convencional')
        result=np.asarray(self.model.predict(np.asarray(vector,dtype=float).reshape(1,-1))[0],dtype=float)
        if result.shape!=(2,) or not np.isfinite(result).all():
            raise RuntimeError('Predicción de MLP inválida')
        return result
