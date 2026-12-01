"""Estados del módulo de visión."""
from enum import Enum
class VisionState(str,Enum):
    IDLE='INACTIVO'
    ADJUSTING='AJUSTANDO'
    READY='LISTO'
    CAPTURING='CAPTURANDO'
    CAPTURED='CAPTURA_GUARDADA'
    CANCELLED='CANCELADO'
    ERROR='ERROR'
