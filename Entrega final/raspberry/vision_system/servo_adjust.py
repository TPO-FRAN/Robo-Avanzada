"""Corrección de centroide con Jacobiano visual 2x2 CALIBRADO; sin IMU/ultrasónicos."""
import numpy as np


def calculate_servo_target(
        center_xy:tuple[float,float], image_shape, current_angles:tuple[int,int],
        jacobian, limits=((0,180),(0,180)), max_step=2.0, gain=0.45,
    ) -> tuple[int,int]:
    if jacobian is None:
        raise RuntimeError('Falta calibración del Jacobiano px/grado: no se moverán servos')
    J=np.asarray(jacobian,dtype=np.float64)
    if J.shape!=(2,2) or not np.isfinite(J).all() or np.linalg.cond(J)>100:
        raise RuntimeError('Jacobiano visual singular o mal condicionado; calibrar antes de AJUSTAR')
    h,w=image_shape[:2]
    error=np.array([center_xy[0]-w/2,center_xy[1]-h/2],dtype=np.float64)
    correction=-gain*np.linalg.solve(J,error)
    correction=np.clip(correction,-abs(max_step),abs(max_step))
    angles=[]
    for current,delta,limit in zip(current_angles,correction,limits):
        requested=int(round(current+delta))
        bounded=max(limit[0],min(limit[1],requested))
        angles.append(bounded)
    if tuple(angles)==tuple(current_angles):
        raise RuntimeError('Corrección menor a resolución del servo o límite alcanzado')
    return tuple(angles)
