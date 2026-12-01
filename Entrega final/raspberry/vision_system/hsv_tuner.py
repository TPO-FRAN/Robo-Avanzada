"""Calibrador HSV de NARANJA, SOLO cámara móvil. Ventana requiere escritorio gráfico.
    python -m vision_system.hsv_tuner
    python -m vision_system.hsv_tuner --image foto.jpg
Pulsa 'g' para guardar parámetros en config.json y 'q' para salir.
"""
import argparse,json
from pathlib import Path
import cv2
from .config import CONFIG_PATH,load_config
from .camera_mobile import CamaraMovil
from .segmentation import orange_mask

def run():
    a=argparse.ArgumentParser();a.add_argument('--image',type=Path,help='Calibrar con foto en lugar de abrir cámara');args=a.parse_args()
    cfg=None
    if args.image:
        frame=cv2.imread(str(args.image))
        if frame is None:raise ValueError('No se puede leer la fotografía')
    else:
        cfg=load_config()
    data=json.loads(CONFIG_PATH.read_text(encoding='utf-8'))
    init_low=data['segmentation']['hsv_min'];init_high=data['segmentation']['hsv_max']
    cv2.namedWindow('HSV NARANJA - CAMARA MOVIL',cv2.WINDOW_NORMAL)
    for i,name,max_val,val in [(0,'H min',179,init_low[0]),(1,'S min',255,init_low[1]),(2,'V min',255,init_low[2]),
                                (3,'H max',179,init_high[0]),(4,'S max',255,init_high[1]),(5,'V max',255,init_high[2])]:
        cv2.createTrackbar(name,'HSV NARANJA - CAMARA MOVIL',val,max_val,lambda x:None)
    def loop(cam=None):
        while True:
            current=cam.leer() if cam else frame
            vals=[cv2.getTrackbarPos(name,'HSV NARANJA - CAMARA MOVIL') for name in ('H min','S min','V min','H max','S max','V max')]
            lo,hi=vals[:3],vals[3:]
            mask=orange_mask(current,lo,hi)
            cv2.imshow('HSV NARANJA - CAMARA MOVIL',current)
            cv2.imshow('MASCARA NARANJA',mask)
            key=cv2.waitKey(20)&0xff
            if key in (ord('q'),27):return
            if key==ord('g'):
                if any(a>b for a,b in zip(lo,hi)):
                    print('[ERROR] cada mínimo debe ser <= máximo (naranja normal no cruza tono 179→0)');continue
                data['segmentation']['hsv_min']=lo;data['segmentation']['hsv_max']=hi
                CONFIG_PATH.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
                print('[GUARDADO]',CONFIG_PATH,'HSV',lo,hi)
    try:
        if cfg:
            with CamaraMovil(usb=cfg.usb,csi=cfg.csi,ancho=cfg.width,alto=cfg.height) as cam:loop(cam)
        else:loop()
    finally:cv2.destroyAllWindows()
if __name__=='__main__':run()
