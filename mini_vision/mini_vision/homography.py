import numpy as np
import math

def project(u,v,H):
    h=np.asarray(H,dtype=float).reshape((3,3))
    q=h@np.array([u,v,1.])
    if not np.isfinite(q).all() or abs(q[2])<1e-9:return None
    return float(q[0]/q[2]),float(q[1]/q[2])

def inside_roi(u,v,roi):
    import cv2
    if len(roi)<3:return False
    return cv2.pointPolygonTest(np.asarray(roi,dtype=np.float32),(float(u),float(v)),False)>=0
