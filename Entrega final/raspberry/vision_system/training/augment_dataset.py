"""Generate synthetic marker photos from ONE reference per class.

Usage from Entrega final/raspberry:
 python -m vision_system.training.augment_dataset --n 120 --seed 2026

All outputs are synthetic transformations of a single source image per class.
They MUST NOT be counted as independent real sessions or real validation.
No camera, UART, firmware or robot actuator is used.
"""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np

from ..segmentation import orange_mask, marker_contours

ROOT = Path(__file__).resolve().parents[1]
CLASSES = ("jengibre", "semicirculo", "cuadrado", "triangulo")
EXTENSIONS = (".webp", ".jpg", ".jpeg", ".png")
OUTPUT_WH = (640, 480)


def source_for(folder: Path, name: str) -> Path:
    for extension in EXTENSIONS:
        path = folder / (name + extension)
        if path.is_file():
            return path
    raise FileNotFoundError(f"Falta foto original para {name} en {folder}")


def source_cutout(path: Path):
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"No se puede leer {path}")
    # Start from the orange HSV range used in the existing vision pipeline.
    mask = orange_mask(image, (5, 100, 100), (26, 255, 255))
    cs = marker_contours(mask, 1000, 0.85)
    if not cs:
        raise ValueError(f"No se detecta una silueta naranja en {path}")
    main = np.zeros(mask.shape, dtype=np.uint8)
    cv2.drawContours(main, [cs[0]], -1, 255, thickness=cv2.FILLED)
    x, y, w, h = cv2.boundingRect(cs[0])
    pad = 8
    x0, y0 = max(0, x-pad), max(0, y-pad)
    x1, y1 = min(image.shape[1], x+w+pad), min(image.shape[0], y+h+pad)
    crop = image[y0:y1,x0:x1]
    alpha = main[y0:y1,x0:x1]
    return crop, alpha


def background(rng, width=640, height=480):
    # Synthetic soil, concrete and neutral-paper surfaces, no real terrain assumed.
    bases = [
        (169,178,184),   # neutral grey, BGR
        (125,154,181),   # light clay
        (81,116,148),    # soil, brown
        (97,129,153),    # sand
        (114,124,117),   # muted greenery
        (183,193,196),   # paper / grey
    ]
    base = np.array(bases[int(rng.integers(len(bases)))], dtype=np.float32)
    tiny = rng.normal(0, 12, (24,32)).astype(np.float32)
    clouds = cv2.resize(tiny,(width,height),interpolation=cv2.INTER_CUBIC)
    noise = rng.normal(0, 4, (height,width)).astype(np.float32)
    yy,xx = np.mgrid[0:height,0:width]
    light = rng.uniform(-13,13) * (xx/width-.5) + rng.uniform(-13,13)*(yy/height-.5)
    bg = base[None,None,:]+(clouds+noise+light)[:,:,None]
    bg = np.clip(bg,0,255).astype(np.uint8)
    if rng.random()<.35:
        for _ in range(int(rng.integers(5,22))):
            x=int(rng.integers(0,width));y=int(rng.integers(0,height))
            color=tuple(int(v) for v in np.clip(base+rng.normal(-16,15,3),0,255))
            cv2.line(bg,(x,y),(x+int(rng.integers(-20,21)),y+int(rng.integers(-15,16))),color,1)
    return bg


def synthesize(crop, original_mask, rng):
    w,h=OUTPUT_WH
    source_height,source_width=crop.shape[:2]
    target_height=float(rng.uniform(125,272))
    target_width=target_height * source_width/max(source_height,1) * float(rng.uniform(.88,1.12))
    theta=float(rng.uniform(-180,180)*np.pi/180)
    c,s=np.cos(theta),np.sin(theta)
    corners=np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]],dtype=np.float32)
    points=np.column_stack([corners[:,0]*target_width,corners[:,1]*target_height]).astype(np.float32)
    rotate=np.array([[c,-s],[s,c]],dtype=np.float32)
    points=points@rotate.T
    # Perspective and hand-cut irregularity, not a different geometric class.
    points+=rng.normal(0,.025,(4,2)).astype(np.float32)*np.array([target_width,target_height],dtype=np.float32)
    cx=float(rng.uniform(245,395))
    cy=float(rng.uniform(200,280))
    points+=np.array([cx,cy],dtype=np.float32)
    # Shift if necessary to keep the entire figure in the 640x480 frame.
    low=points.min(axis=0);high=points.max(axis=0)
    points[:,0]+=max(10-low[0],0)+min(w-10-high[0],0)
    points[:,1]+=max(10-low[1],0)+min(h-10-high[1],0)
    src=np.array([[0,0],[source_width-1,0],[source_width-1,source_height-1],[0,source_height-1]],dtype=np.float32)
    H=cv2.getPerspectiveTransform(src,points)
    fg=cv2.warpPerspective(crop,H,(w,h),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    mask=cv2.warpPerspective(original_mask,H,(w,h),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    background_image=background(rng,w,h).astype(np.float32)
    # Soft realistic shadow displaced from the paper cutout.
    shadow=cv2.GaussianBlur(mask,(21,21),0).astype(np.float32)/255
    offset_x=int(rng.integers(1,10));offset_y=int(rng.integers(1,12))
    affine=np.float32([[1,0,offset_x],[0,1,offset_y]])
    shadow=cv2.warpAffine(shadow,affine,(w,h))
    background_image*=1-.17*shadow[:,:,None]
    # Re-color within realistic fluorescent orange ranges while preserving texture.
    hsv=cv2.cvtColor(fg,cv2.COLOR_BGR2HSV)
    hsv[:,:,0]=np.uint8(int(rng.integers(8,22)))
    hsv[:,:,1]=np.uint8(int(rng.integers(190,255)))
    factor=float(rng.uniform(.65,1.10))
    hsv[:,:,2]=np.uint8(np.clip(hsv[:,:,2].astype(np.float32)*factor,120,255))
    fg=cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR).astype(np.float32)
    a=cv2.GaussianBlur(mask,(3,3),0).astype(np.float32)[:,:,None]/255
    result=np.clip(a*fg+(1-a)*background_image,0,255).astype(np.uint8)
    if rng.random()<.20:
        result=cv2.GaussianBlur(result,(3,3),float(rng.uniform(.2,.9)))
    return result


def run(source_dir:Path, output_dir:Path, count:int, seed:int):
    if count<10 or count>5000:
        raise ValueError('Usa --n entre 10 y 5000')
    rng=np.random.default_rng(seed)
    stats={}
    for name in CLASSES:
        origin=source_for(source_dir,name)
        crop,mask=source_cutout(origin)
        dst=output_dir/name
        dst.mkdir(parents=True,exist_ok=True)
        valid=0;tries=0
        while valid<count and tries<count*15:
            tries+=1
            image=synthesize(crop,mask,rng)
            detected=orange_mask(image,(5,100,100),(26,255,255))
            cs=marker_contours(detected,600,.75)
            if not cs:
                continue
            area=cv2.contourArea(cs[0])
            if area<4000:
                continue
            # session_id='synt' is intentional. These aren't real independent sessions.
            path=dst/f'synt_{valid:04}.jpg'
            quality=int(rng.integers(85,98))
            if not cv2.imwrite(str(path),image,[cv2.IMWRITE_JPEG_QUALITY,quality]):
                raise IOError(f'No se pudo guardar {path}')
            valid+=1
        if valid!=count:
            raise RuntimeError(f'No se alcanzaron {count} imágenes de {name}: {valid} válidas')
        stats[name]={'source':str(origin),'generated':valid,'attempts':tries}
        print(f'[OK] {name}: {valid} imágenes sintéticas (de 1 original)')
    print('[ADVERTENCIA] Todas las imágenes de cada clase derivan de una única foto: NO hay validación independiente.')
    return stats


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--sources',type=Path,default=ROOT/'dataset'/'fuentes')
    p.add_argument('--output',type=Path,default=ROOT/'dataset'/'originales')
    p.add_argument('--n',type=int,default=120)
    p.add_argument('--seed',type=int,default=2026)
    args=p.parse_args()
    stats=run(args.sources,args.output,args.n,args.seed)
    report=ROOT/'dataset'/'origen_sintetico.json'
    report.write_text(json.dumps({'synthetic_only':True,'single_source_per_class':True,'seed':args.seed,'classes':stats},indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('[OK] Procedencia registrada en',report)
