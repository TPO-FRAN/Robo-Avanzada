"""Selecciona el mismo marcador a través del tiempo con posición del centroide."""
from .features import MarkerFeatures,extract_features

class TargetTracker:
    def __init__(self,max_jump_px:int=100):
        self.last=None
        self.max_jump_px=float(max_jump_px)

    def select(self,contours) -> MarkerFeatures|None:
        choices=[v for c in contours if (v:=extract_features(c)) is not None]
        if not choices:
            self.last=None
            return None
        if self.last is None:
            out=max(choices,key=lambda q:q.area_px2)
        else:
            x0,y0=self.last
            out=min(choices,key=lambda q:(q.cx-x0)**2+(q.cy-y0)**2)
            if (out.cx-x0)**2+(out.cy-y0)**2 > self.max_jump_px**2:
                self.last=None
                return None
        self.last=(out.cx,out.cy)
        return out
