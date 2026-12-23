"""Bounded CTRV hypothesis. Estimate from map observations, not camera pixel coordinates."""
import math
from collections import deque

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

class MotionHistory:
    def __init__(self,cfg):
        self.cfg=cfg
        self.samples=deque(maxlen=12)
    def clear(self):
        self.samples.clear()
    def add(self,t,x,y,source):
        if not all(math.isfinite(v) for v in (t,x,y)): return
        if self.samples and t<=self.samples[-1][0]: return
        # A source switch can introduce a calibration jump. Do not differentiate it.
        if self.samples and self.samples[-1][3]!=source: self.clear()
        if self.samples:
            a=self.samples[-1]
            if math.hypot(x-a[1],y-a[2])/(t-a[0])>self.cfg["max_target_speed_mps"]:
                self.clear()
        self.samples.append((t,x,y,source))
    def estimate(self,now):
        if not self.samples: return None
        t,x,y,_=self.samples[-1]
        if not 0<=now-t<=self.cfg["history_max_age_sec"]: return None
        if len(self.samples)<2: return x,y,0.,0.,False
        a=self.samples[-2]
        dt=t-a[0]; dx=x-a[1];dy=y-a[2]
        return x,y,dx/dt,dy/dt,True
    def predict(self,now):
        e=self.estimate(now)
        if e is None: return None
        x,y,vx,vy,valid=e
        if not valid: return x,y
        h=min(self.cfg["prediction_horizon_sec"],max(0.,now-self.samples[-1][0])+0.5)
        speed=math.hypot(vx,vy);yaw=math.atan2(vy,vx);omega=0.
        if len(self.samples)>=3 and speed>0.03:
            a,b,c=list(self.samples)[-3:]
            dx,dy=b[1]-a[1],b[2]-a[2]
            if math.hypot(dx,dy)>0.02:
                dt_mid=(c[0]-a[0])/2
                omega=max(-2.,min(2.,wrap(yaw-math.atan2(dy,dx))/dt_mid))
        if abs(omega)<1e-3: return x+vx*h,y+vy*h
        return x+speed/omega*(math.sin(yaw+omega*h)-math.sin(yaw)),y+speed/omega*(math.cos(yaw)-math.cos(yaw+omega*h))
