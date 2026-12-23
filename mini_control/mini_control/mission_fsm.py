import math
from dataclasses import dataclass
from mini_common.contracts import fresh,usable
from mini_common.static_grid import map_approach
from mini_control.search_manager import SearchManager

HOLD,NAV2,FOLLOW=0,1,2

@dataclass(frozen=True)
class Decision:
    state:str
    mode:int
    source:str=""
    goal:tuple|None=None
    reason:str=""
    tag:str=""

def observation_status(obs,source,now,cfg):
    """Only correct source/target/frame negative frames count as absence."""
    t=cfg["tracking"][source]
    if not fresh(obs,now,t["timeout_sec"]):return "STALE"
    expected=cfg["frames"]["map" if source=="global" else "base"]
    if obs.source!=source or obs.target_id!=cfg["target_id"] or obs.class_name!="rc_car" or obs.frame!=expected:return "INVALID"
    if not obs.detected:return "NEGATIVE"
    return "USABLE" if usable(obs,now,cfg) else "UNUSABLE"

class MissionFSM:
    """Single pure decision owner for acquire, approach, loss, search, scan and hold."""
    def __init__(self,cfg,search_cfg=None):
        self.cfg=cfg;self.search=SearchManager(search_cfg) if search_cfg is not None else None
        self.reset()
    def reset(self):
        self.enabled=False
        self._stable={"local":0,"global":0}
        self._last={"local":None,"global":None}
        self.ever_seen=False;self.loss_announced=False
        if self.search:self.search.clear()
    def _valid(self,obs,source,now):
        if observation_status(obs,source,now,self.cfg)!="USABLE":
            self._stable[source]=0;self._last[source]=None;return False
        if obs.stamp!=self._last[source]:
            self._stable[source]+=1;self._last[source]=obs.stamp
        return self._stable[source]>=self.cfg["tracking"]["stable_frames"]
    def _acquired(self):
        self.ever_seen=True;self.loss_announced=False
        if self.search and self.search.started is not None:self.search.clear()
    def step(self,now,global_obs,local_obs,robot_pose,nav_ready=True,fault=False,grid=None,prediction=None,local_map_position=None):
        if fault:return Decision("FAULT",HOLD,reason="fault")
        if not self.enabled:return Decision("IDLE",HOLD,reason="operator disabled")
        gs=observation_status(global_obs,"global",now,self.cfg)
        ls=observation_status(local_obs,"local",now,self.cfg)
        g=self._valid(global_obs,"global",now);l=self._valid(local_obs,"local",now)
        t=self.cfg["tracking"]
        if l:
            self._acquired()
            if robot_pose is None or local_map_position is None:return Decision("WAIT_NAV",HOLD,"local",reason="camera-time TF unavailable")
            if grid is None:return Decision("WAIT_MAP",HOLD,"local",reason="static map unavailable")
            kind,goal=map_approach(grid,robot_pose,local_map_position,t["desired_distance_m"],t["distance_deadband_m"])
            direct=grid.line_free(robot_pose,local_map_position)
            if kind=="hold" and direct:return Decision("HOLD_DISTANCE",HOLD,"local",reason="distance and line of sight satisfied")
            if kind=="goal" and direct:
                # Direct follower is allowed only if its own radial stand-off is map-clear.
                dx=local_map_position[0]-robot_pose[0];dy=local_map_position[1]-robot_pose[1]
                dist=math.hypot(dx,dy);factor=max(0.,1-t["desired_distance_m"]/max(dist,1e-9))
                radial=(robot_pose[0]+dx*factor,robot_pose[1]+dy*factor)
                if grid.line_free(robot_pose,radial,True):
                    return Decision("LOCAL_FOLLOW",FOLLOW,"local",reason="fresh local observation and clear corridor")
            if kind=="goal" and nav_ready:
                return Decision("GLOBAL_APPROACH",NAV2,"local",goal,"local target across blocked corridor; Nav2 stand-off","approach")
            if g:  # Global independent metric observation may provide a valid approach.
                pass
            else:return Decision("WAIT_APPROACH",HOLD,"local",reason="no safe local corridor or reachable Nav2 goal")
        if g:
            self._acquired()
            if robot_pose is None or not nav_ready:return Decision("WAIT_NAV",HOLD,"global",reason="localization or Nav2 not ready")
            if grid is None:return Decision("WAIT_MAP",HOLD,"global",reason="static occupancy map not available")
            kind,goal=map_approach(grid,robot_pose,global_obs.position,t["desired_distance_m"],t["distance_deadband_m"])
            if kind=="hold":return Decision("HOLD_DISTANCE",HOLD,"global",reason="distance and line of sight satisfied")
            if kind=="blocked":return Decision("WAIT_APPROACH",HOLD,"global",reason="no reachable visible stand-off pose")
            return Decision("GLOBAL_APPROACH",NAV2,"global",goal,"static-map stand-off goal","approach")
        if "USABLE" in (gs,ls) or "UNUSABLE" in (gs,ls):
            return Decision("VERIFY_TARGET",HOLD,reason="positive detection awaiting stable valid metric data")
        if "NEGATIVE" not in (gs,ls):
            return Decision("WAIT_SENSOR",HOLD,reason="no fresh valid positive or negative camera frames")
        if ls!="NEGATIVE":return Decision("WAIT_SENSOR",HOLD,reason="fresh local negative frame required for scan")
        if self.ever_seen and not self.loss_announced:
            self.loss_announced=True
            return Decision("TARGET_LOST",HOLD,reason="target lost; preserve bounded motion history")
        if self.search is None or not self.search.cfg["enabled"]:
            return Decision("WAIT_TARGET",HOLD,reason="search disabled")
        if robot_pose is None or not nav_ready:return Decision("WAIT_NAV",HOLD,reason="search requires localization and Nav2")
        if grid is None:return Decision("WAIT_MAP",HOLD,reason="search requires static occupancy map")
        if self.search.started is None:
            self.search.begin(now,robot_pose,prediction,gs=="NEGATIVE",grid)
            if not self.search.goals:
                self.search.finished=True
                return Decision("SEARCH_EXHAUSTED",HOLD,reason="no configured reachable search poses")
            return Decision("SEARCH_PLAN",HOLD,reason="ordered map-validated scan poses")
        self.search.observe_negative(local_obs.stamp)
        goal=self.search.goal(now)
        if self.search.exhausted(now):return Decision("SEARCH_EXHAUSTED",HOLD,reason="finite search finished or timed out")
        if goal is None:return Decision("SEARCH_SCAN",HOLD,reason="arrived; dwell for detection frames")
        # Revalidate after static map change / localization drift.
        if not grid.safe(goal) or not math.isfinite(grid.path_distance(robot_pose,goal)):
            self.search.arrived(now,False)
            return Decision("SEARCH_PLAN",HOLD,reason="skip now-unreachable scan pose")
        return Decision("SEARCH_WAYPOINT",NAV2,goal=goal,reason=f"scan {self.search.current.waypoint_id}",tag=self.search.tag)
