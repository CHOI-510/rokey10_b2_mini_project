from mini_common.config import seconds
from mini_common.contracts import Observation

def from_msg(msg, source, received):
    # Do not allow stream impersonation.
    if msg.source != source:
        return None
    return Observation(source,seconds(msg.header.stamp),received,msg.detected,msg.confidence,
                       msg.header.frame_id,msg.class_name,msg.target_id,
                       (msg.position.x,msg.position.y) if msg.position_valid else None,
                       msg.distance_m if msg.distance_valid else None,
                       msg.bearing_rad if msg.distance_valid else None,seconds(msg.depth_stamp))
