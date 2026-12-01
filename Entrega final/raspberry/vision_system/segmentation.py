"""Máscara HSV naranja y extracción de contornos (adaptada conceptualmente del ZIP rover_codigo)."""
import cv2
import numpy as np


def orange_mask(frame_bgr: np.ndarray, hsv_min, hsv_max) -> np.ndarray:
    blurred=cv2.GaussianBlur(frame_bgr,(5,5),0)
    hsv=cv2.cvtColor(blurred,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array(hsv_min,dtype=np.uint8),np.array(hsv_max,dtype=np.uint8))
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5))
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
    return cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)


def marker_contours(mask: np.ndarray, min_area: float=600, max_area_ratio: float=0.75):
    countours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    image_area=float(mask.shape[0]*mask.shape[1])
    valid=[]
    for c in countours:
        a=cv2.contourArea(c)
        if min_area<=a<=max_area_ratio*image_area and cv2.moments(c)['m00']>0:
            valid.append(c)
    return sorted(valid,key=cv2.contourArea,reverse=True)
