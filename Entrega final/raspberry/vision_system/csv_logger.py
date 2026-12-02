"""Registro CSV de 21 columnas, sin máscaras ni posiciones de servos."""
import csv
from pathlib import Path

COLUMNS=[
 'capture_id','timestamp','figura','clasificacion_score','centroide_x','centroide_y','area_px2',
 'hu_1','hu_2','hu_3','hu_4','hu_5','hu_6','hu_7',
 'imu_yaw_deg','ultrasonico_1_cm','ultrasonico_2_cm','temperatura_c','ldr_pct','estado_ajuste','imagen_path'
]

def append_capture_csv(path:Path,row:dict)->None:
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    if set(row)!=set(COLUMNS):
        raise ValueError(f'Columnas incorrectas, faltan: {set(COLUMNS)-set(row)}; sobran: {set(row)-set(COLUMNS)}')
    # No agregar filas de 21 columnas a un CSV previo de 19: evita datos desalineados.
    if path.exists() and path.stat().st_size:
        with path.open('r',newline='',encoding='utf-8') as existing:
            header = next(csv.reader(existing), [])
        if header != COLUMNS:
            raise ValueError(
                'Encabezados de resultados.csv incompatibles (antes 19, ahora 21). '
                'Respalda y renombra el CSV antiguo antes de continuar.'
            )
    with path.open('a+',newline='',encoding='utf-8') as f:
        f.seek(0,2)
        needs_header=f.tell()==0
        writer=csv.DictWriter(f,fieldnames=COLUMNS)
        if needs_header:
            writer.writeheader()
        writer.writerow(row)
        f.flush()
