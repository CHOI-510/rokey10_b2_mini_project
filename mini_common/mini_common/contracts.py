from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Observation:
    source: str
    stamp: float
    received: float
    detected: bool
    confidence: float
    frame: str
    class_name: str = "rc_car"
    target_id: str = "rc_car_1"
    position: tuple | None = None
    distance: float | None = None
    bearing: float | None = None
    depth_stamp: float = 0.0

def fresh(obs, now, ttl):
    return (obs is not None and math.isfinite(obs.stamp) and obs.stamp > 0
            and -0.1 <= now-obs.stamp <= ttl and 0 <= now-obs.received <= ttl)

def usable(obs, now, cfg):
    if obs is None or obs.source not in ("global","local"):
        return False
    c=cfg["tracking"][obs.source]
    if not fresh(obs,now,c["timeout_sec"]) or not obs.detected or obs.class_name != "rc_car" or obs.target_id != cfg["target_id"]:
        return False
    if not math.isfinite(obs.confidence) or not c["confidence_min"] <= obs.confidence <= 1:
        return False
    if obs.source == "global":
        return (obs.frame == cfg["frames"]["map"] and obs.position is not None
                and all(math.isfinite(x) for x in obs.position))
    return (obs.frame == cfg["frames"]["base"] and obs.distance is not None
            and obs.bearing is not None and math.isfinite(obs.distance) and obs.distance > 0
            and math.isfinite(obs.bearing) and abs(obs.bearing)<=math.pi
            and obs.depth_stamp > 0 and -0.1 <= now-obs.depth_stamp <= c["depth_timeout_sec"]
            and abs(obs.stamp-obs.depth_stamp)<=c["max_rgb_depth_skew_sec"])
