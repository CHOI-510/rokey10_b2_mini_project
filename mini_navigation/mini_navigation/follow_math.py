import math

def follow_velocity(distance,bearing,cfg):
    t=cfg["tracking"]
    if not (math.isfinite(distance) and math.isfinite(bearing)) or distance<=0:
        return 0.0,0.0
    error=distance-t["desired_distance_m"]
    if error <= t["distance_deadband_m"]:
        return 0.0,0.0
    w=max(-t["max_angular_velocity"],min(t["max_angular_velocity"],t["kp_angular"]*bearing))
    v=0.0 if abs(bearing)>t["forward_bearing_limit_rad"] else min(t["max_linear_velocity"],max(0.,t["kp_linear"]*error))
    return v,w
