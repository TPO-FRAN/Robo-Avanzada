"""Captura observaciones para calibrar Jacobiano SIN AUTOMATIZAR movimiento.

Requiere: Raspberry conectada, cámara móvil configurada, ESP32 real.
Apaga main.py antes de iniciar (no se comparten dos instancias del UART).
Operador elige pares seguros de ángulos y confirma cada posición. El script manda
BRAZO vía el controlador oficial. AVISO: al terminar envía ALTO.

Uso: python -m vision_system.training.registro_calibracion
"""
from pathlib import Path
import argparse,csv,time
from ..camera_mobile import CamaraMovil
from ..config import load_config
from ..segmentation import orange_mask,marker_contours
from ..features import extract_features
from ..hardware_adapter import HardwareAdapter
from control import RoverController, SERIAL_PORT, BAUD_RATE

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'dataset'/'calibracion_brazo.csv'

def run():
    parser=argparse.ArgumentParser(description='Calibración supervisada de servos, no ejecutar main.py a la vez')
    parser.add_argument('--serial-port',default=SERIAL_PORT)
    parser.add_argument('--baudrate',type=int,default=BAUD_RATE)
    args=parser.parse_args()
    print('ATENCIÓN: programa solo para calibración supervisada; detén main.py primero.')
    print('El ESP32 moverá físicamente los servos cuando escribas ángulos. Mantén libre el brazo.')
    if input('¿Confirmas calibración supervisada? escribe SI: ').strip().upper()!='SI':return
    cfg=load_config()
    controller=RoverController(serial_port=args.serial_port,baud=args.baudrate)
    if not controller.start():raise RuntimeError('No se pudo conectar al ESP32 real')
    hw=HardwareAdapter(controller);rows=[]
    try:
        with CamaraMovil(usb=cfg.usb,csi=cfg.csi,ancho=cfg.width,alto=cfg.height) as cam:
            while True:
                raw=input('Ángulos base codo (ej. 90 100), o FIN: ').strip()
                if raw.upper() in ('FIN','Q','SALIR'):break
                try:base,elbow=map(int,raw.split())
                except Exception:print('[ERROR] Escribe 2 números enteros');continue
                if not(cfg.servo_limits[0][0]<=base<=cfg.servo_limits[0][1] and
                       cfg.servo_limits[1][0]<=elbow<=cfg.servo_limits[1][1]):
                    print('[ERROR] Ángulos fuera de límites seguros config.json');continue
                hw.set_arm(base,elbow)
                input('Verifica posición final y estabilidad visual. Presiona ENTER para registrar: ')
                feature=None
                for _ in range(5):
                    frame=cam.leer()
                    cs=marker_contours(orange_mask(frame,cfg.hsv_min,cfg.hsv_max),cfg.min_area,cfg.max_area_ratio)
                    feature=extract_features(cs[0]) if cs else None
                    if feature:break
                    time.sleep(0.1)
                if feature is None:
                    print('[ERROR] No se detectó marcador; observación no guardada');continue
                rows.append({'base_deg':base,'codo_deg':elbow,'cx':round(feature.cx,3),'cy':round(feature.cy,3)})
                print(f'[OK] Observación {len(rows)}: centroide=({feature.cx:.1f},{feature.cy:.1f})')
    finally:
        try:hw.stop_arm_via_alto()
        finally:controller.stop()
    if rows:
        OUT.parent.mkdir(parents=True,exist_ok=True)
        with OUT.open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=['base_deg','codo_deg','cx','cy']);w.writeheader();w.writerows(rows)
        print(f'[OK] {len(rows)} observaciones guardadas: {OUT}')
        print('Calcula: python -m vision_system.training.calibrate_jacobian vision_system/dataset/calibracion_brazo.csv')
if __name__=='__main__':run()
