"""Finite waypoint/scan plan. Coordinates are provided by team, not inferred from photos."""
from dataclasses import dataclass
import math

def inside(point,polygon):
    x,y=point;hit=False
    if len(polygon)<3:return False
    for i,(ax,ay) in enumerate(polygon):
        bx,by=polygon[i-1]
        if (ay>y)!=(by>y) and x<(bx-ax)*(y-ay)/(by-ay)+ax:hit=not hit
    return hit

def coverage_rank(p,cfg,global_negative):
    if not global_negative:return 0
    # Homography footprint alone does not prove visibility behind a partition.
    visibility=p.get("webcam_visibility","auto")
    if visibility=="blind":return 0
    if visibility=="visible":return 2
    if visibility=="unknown":return 1
    xy=(float(p["x"]),float(p["y"]))
    if any(inside(xy,poly) for poly in cfg.get("webcam_occlusions",[])):return 0
    if inside(xy,cfg.get("webcam_coverage",[])):return 2
    return 0 if cfg.get("webcam_coverage") else 1

@dataclass(frozen=True)
class ScanPose:
    waypoint_id:str
    zone:str
    goal:tuple

def make_plan(cfg,robot,prediction,global_negative,grid=None):
    if robot is None:return []
    pts=[]
    for p in cfg["waypoints"]:
        if not p.get("enabled",True):continue
        xy=(float(p["x"]),float(p["y"]))
        if not all(math.isfinite(x) for x in xy):continue
        cost=grid.path_distance(robot,xy) if grid else math.hypot(xy[0]-robot[0],xy[1]-robot[1])
        if not math.isfinite(cost):continue
        # Hint only: nearest eligible point to bounded extrapolation. Rank path distance,
        # not straight-line distance through cardboard.
        hint=math.hypot(xy[0]-prediction[0],xy[1]-prediction[1]) if prediction else 0.
        pts.append(((coverage_rank(p,cfg,global_negative),hint,cost,p["id"]),p))
    out=[]
    for _,p in sorted(pts,key=lambda item:item[0]):
        for angle in p.get("headings_deg",cfg["scan_headings_deg"]):
            if not math.isfinite(float(angle)):continue
            out.append(ScanPose(p["id"],p.get("zone",""),(float(p["x"]),float(p["y"]),math.radians(float(angle)))))
    return out

def plan_search(cfg,robot,prediction,global_healthy,grid=None):
    return [scan.goal for scan in make_plan(cfg,robot,prediction,global_healthy,grid)]

class SearchManager:
    def __init__(self,cfg):
        self.cfg=cfg;self.generation=0;self.clear()
    def clear(self):
        self.generation+=1
        self.started=None;self.goals=[];self.index=0;self.dwell_until=None;self.finished=False;self.prediction=None;self.arrived_at=None;self.scan_frames=0;self.last_scan_stamp=None
    def begin(self,now,robot,prediction,global_healthy,grid=None):
        if self.started is not None:return
        self.started=now;self.prediction=prediction
        self.goals=make_plan(self.cfg,robot,prediction,global_healthy,grid)
    @property
    def current(self):
        return self.goals[self.index] if self.index<len(self.goals) else None
    @property
    def tag(self):return f"search:{self.generation}:{self.index}"
    def goal(self,now):
        if self.started is None or self.exhausted(now):return None
        if self.dwell_until is not None:
            if now<self.dwell_until or self.scan_frames<self.cfg.get("scan_min_frames",0):return None
            self.index+=1;self.dwell_until=None;self.arrived_at=None;self.scan_frames=0;self.last_scan_stamp=None
        if self.index>=len(self.goals):self.finished=True;return None
        return self.current.goal
    def arrived(self,now,success,tag=None):
        if (tag is not None and tag!=self.tag) or self.current is None or self.dwell_until is not None or self.finished:return False
        if success:
            self.dwell_until=now+self.cfg["scan_dwell_sec"];self.arrived_at=now;self.scan_frames=0;self.last_scan_stamp=None
        else:
            # A failed Nav2 goal advances one scan pose. Never retry forever.
            self.index+=1
        return True
    def observe_negative(self,stamp):
        if self.arrived_at is not None and stamp>self.arrived_at and (self.last_scan_stamp is None or stamp>self.last_scan_stamp):
            self.scan_frames+=1;self.last_scan_stamp=stamp
    def exhausted(self,now):
        return self.finished or (self.started is not None and now-self.started>self.cfg["max_duration_sec"])
