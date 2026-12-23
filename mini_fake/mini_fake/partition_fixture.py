"""Synthetic photo-inspired layout: exterior walls, peninsula joined to lower edge,
left start and right hidden target. NOT measured coordinates."""
import math
from mini_common.static_grid import StaticGrid

def fixture(partition=True,clearance=0.20):
    r=0.05
    if partition:
        w,h=64,52;origin=(0.,0.,0.)
        data=[]
        for y in range(h):
            for x in range(w):
                # wall with a small return creating an L-shaped blind area.
                wall=(29<=x<=31 and y<=32) or (29<=x<=38 and 30<=y<=32)
                data.append(100 if wall or x in (0,w-1) or y in (0,h-1) else 0)
        return StaticGrid(w,h,r,origin,data,clearance),(.72,.78,0.),(2.25,.65)
    w,h=120,100;origin=(-2.,-2.,0.)
    data=[100 if x in (0,w-1) or y in (0,h-1) else 0 for y in range(h) for x in range(w)]
    return StaticGrid(w,h,r,origin,data,clearance),(0.,0.,0.),(1.4,.2)

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

def local_visible(grid,robot,target,max_range=1.3,half_fov=.65):
    dx,dy=target[0]-robot[0],target[1]-robot[1]
    return (math.hypot(dx,dy)<=max_range and abs(wrap(math.atan2(dy,dx)-robot[2]))<=half_fov
            and grid.line_free(robot,target))

def target_position(scenario,t):
    if scenario!="partition_loss":return (2.25,.65)
    # Continuous synthetic route around partition end; no through-wall teleport.
    points=[(.72,1.35),(.72,2.18),(2.25,2.18),(2.25,.65)]
    remaining=max(0.,t-8)*.16
    for a,b in zip(points,points[1:]):
        d=math.hypot(b[0]-a[0],b[1]-a[1])
        if remaining<d:return (a[0]+(b[0]-a[0])*remaining/d,a[1]+(b[1]-a[1])*remaining/d)
        remaining-=d
    return points[-1]

def global_visible(scenario,target,t):
    if scenario=="partition_global":return True # synthetic fixed elevated camera sees behind wall
    if scenario=="partition_loss":return not (target[0]>1.65 and target[1]<1.55)
    return not (1.62<=target[0]<=2.95 and .25<=target[1]<=1.55)
