import math

def gate_velocity(mode, mode_age, command, command_age, cfg):
    t=cfg["tracking"]
    if mode not in (1,2) or not 0<=mode_age<=t["mode_timeout_sec"] or command is None or not 0<=command_age<=t["command_timeout_sec"]:
        return 0.,0.
    v,w=command
    if not math.isfinite(v) or not math.isfinite(w):
        return 0.,0.
    return max(0.,min(v,t["max_linear_velocity"])),max(-t["max_angular_velocity"],min(w,t["max_angular_velocity"]))
