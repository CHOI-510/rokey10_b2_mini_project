"""No premature filter/fusion: retain independent source samples; reject old samples."""
from mini_common.ros_observation import from_msg

class TargetManager:
    def __init__(self):
        self.samples={"global":None,"local":None}
    def update(self,msg,source,received):
        obs=from_msg(msg,source,received)
        if obs is None: return
        previous=self.samples[source]
        if previous is None or obs.stamp>previous.stamp:
            self.samples[source]=obs
