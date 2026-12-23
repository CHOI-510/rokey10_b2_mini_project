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
