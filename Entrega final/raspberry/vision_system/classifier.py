"""Perceptrón entrenable de ocho características. SIN reglas de forma inventadas."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from .features import MarkerFeatures

MODEL_PATH=Path(__file__).resolve().parent/'models'/'perceptron.joblib'

@dataclass(frozen=True)
class Classification:
    label: str
    score: float | None
    has_model: bool

class ShapeClassifier:
    def __init__(self, model_path: Path=MODEL_PATH):
        self.model_path=Path(model_path)
        self._model=None
        if self.model_path.is_file():
            import joblib
            self._model=joblib.load(self.model_path)

    @property
    def trained(self)->bool:
        return self._model is not None

    def predict(self, f: MarkerFeatures) -> Classification:
        if self._model is None:
            return Classification('SIN_MODELO',None,False)
        x=f.model_eight.reshape(1,-1)
        label=str(self._model.predict(x)[0])
        score=None
        if hasattr(self._model,'decision_function'):
            vals=np.asarray(self._model.decision_function(x)).ravel()
            if vals.size:
                score=float(np.max(vals))
        # Es margen del perceptrón, NO una probabilidad calibrada.
        return Classification(label,score,True)
