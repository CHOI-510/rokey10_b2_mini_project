"""Scan execution lifecycle; the ranking policy belongs to mini_tracking."""
from mini_tracking.search_strategy import ScanPose, inside, coverage_rank, make_plan, plan_search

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
