"""ROS-independent experiment recorder. Every session has a unique directory and raw append-only CSV.
Time-based trial summaries are observed quantities; never infer task success from STOP.
"""
import csv
import datetime as dt
import json
import math
import os
from pathlib import Path
import re
import statistics
import time
import uuid

SCHEMAS={
    "mission":("state","reason","tracking_enabled","target_id"),
    "mode":("mode","epoch","enabled","reason"),
    "observation":("source","class_name","target_id","detected","confidence","position_valid","x","y","distance_valid","distance_m","bearing_rad","depth_stamp","usable"),
    "estimate":("valid","global_visible","local_visible","selected_source","position_valid","x","y","local_valid","distance_m","bearing_rad","velocity_valid","vx","vy","moving","last_seen"),
    "search":("phase","map_ready","active","waypoint_id","zone","scan_index","scan_total","prediction_valid","prediction_x","prediction_y","detail"),
    "health":("global_fresh","local_fresh","localization_ok","nav_ready","fault","detail"),
    "command":("stream","linear_x","angular_z"),
    "runtime":("source","event","status","detail","capture_stamp","duration_ms","capture_age_ms","rgb_depth_skew_ms","payload_bytes","width","height","encoding","pose_valid","x","y","yaw"),
}
BASE=("session_id","trial_id","elapsed_s","receive_ros_s","header_stamp_s","receive_minus_header_ms","frame_id")
def safe_label(s):
    return re.sub(r"[^a-zA-Z0-9_.-]+","_",str(s))[:60] or "session"
def finite(x):
    return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)
def atom_json(path,data):
    tmp=path.with_suffix(path.suffix+".tmp")
    tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False))
    os.replace(tmp,path)
def stats(values):
    vals=sorted(v for v in values if finite(v))
    if not vals:return {"n":0,"mean":None,"p95":None,"max":None}
    return {"n":len(vals),"mean":statistics.fmean(vals),"p95":vals[math.ceil(len(vals)*.95)-1],"max":vals[-1]}

class Trial:
    def __init__(self,trial_id,t,desired):
        self.id=trial_id;self.start=t;self.desired=desired
        self.state=None;self.state_time=t;self.mode=None;self.mode_time=t
        self.state_seconds={};self.mode_seconds={};self.state_changes=0;self.mode_changes=0
        self.acquire=None;self.first_hold=None;self.first_search=None;self.search_reacquired=None
        self.last_follow_stamp=None;self.errors=[];self.fault=False;self.rows=0;self.nav_results={}
        self.active_before_hold=None;self.hold_started=None;self.switch_gaps_ms=[]
        self.metric_groups={}
    @staticmethod
    def add_duration(store,key,duration):
        if key is not None:store[str(key)]=store.get(str(key),0.)+max(0.,duration)
    def observe(self,kind,t,row,stamp):
        self.rows+=1
        if kind=="mission":
            state=row["state"]
            if state!=self.state:
                self.add_duration(self.state_seconds,self.state,t-self.state_time)
                self.state=state;self.state_time=t;self.state_changes+=1
            if state.startswith("SEARCH") and state!="SEARCH_EXHAUSTED" and self.first_search is None:self.first_search=t
            if state=="HOLD_DISTANCE" and self.first_hold is None:self.first_hold=t
            if state=="FAULT":self.fault=True
        if kind=="mode":
            mode=row["mode"]
            if mode!=self.mode:
                self.add_duration(self.mode_seconds,self.mode,t-self.mode_time)
                if self.mode in (1,2) and mode==0:self.active_before_hold=self.mode;self.hold_started=t
                if mode in (1,2) and self.hold_started is not None:
                    if mode!=self.active_before_hold:self.switch_gaps_ms.append((t-self.hold_started)*1000)
                    self.hold_started=None;self.active_before_hold=None
                self.mode=mode;self.mode_time=t;self.mode_changes+=1
        if kind=="estimate" and row["valid"]:
            if self.acquire is None:self.acquire=t
            if self.first_search is not None and self.search_reacquired is None:self.search_reacquired=t
        if kind=="health" and row["fault"]:self.fault=True
        if kind=="observation" and row["source"]=="local" and self.mode==2 and row["usable"] and stamp and (self.last_follow_stamp is None or stamp>self.last_follow_stamp):
            if finite(row["distance_m"]):
                self.errors.append(abs(row["distance_m"]-self.desired));self.last_follow_stamp=stamp
        if kind=="runtime":
            if row["source"]=="nav2" and row["event"]=="goal_terminal":
                status=row["status"];self.nav_results[status]=self.nav_results.get(status,0)+1
            key=row["source"]+":"+row["event"]
            g=self.metric_groups.setdefault(key,{"times":[],"duration":[],"capture_age":[],"skew":[],"bytes":0,"first_bytes":row.get("payload_bytes") or 0,"statuses":{}})
            g["times"].append(t);g["bytes"]+=row.get("payload_bytes") or 0
            g["statuses"][row["status"]]=g["statuses"].get(row["status"],0)+1
            for target,field in (("duration","duration_ms"),("capture_age","capture_age_ms"),("skew","rgb_depth_skew_ms")):
                if finite(row.get(field)):g[target].append(row[field])
    def summary(self,t,reason):
        states=dict(self.state_seconds);modes=dict(self.mode_seconds)
        self.add_duration(states,self.state,t-self.state_time);self.add_duration(modes,self.mode,t-self.mode_time)
        groups={}
        for k,g in self.metric_groups.items():
            span=g["times"][-1]-g["times"][0]
            # Count interarrival intervals. Payload rate over receiver interval is approximate.
            groups[k]={"count":len(g["times"]),"received_rate_hz":(len(g["times"])-1)/span if span>0 else None,
                       "payload_bytes":g["bytes"],"application_payload_mbps":(g["bytes"]-g["first_bytes"])*8/span/1e6 if span>0 else None,
                       "interarrival_ms":stats([(b-a)*1000 for a,b in zip(g["times"],g["times"][1:])]),"statuses":g["statuses"],"duration_ms":stats(g["duration"]),
                       "capture_age_ms":stats(g["capture_age"]),"rgb_depth_skew_ms":stats(g["skew"])}
        delta=lambda x:None if x is None else max(0.,x-self.start)
        return {"trial_id":self.id,"termination":reason,"outcome":"UNASSESSED","duration_s":max(0.,t-self.start),
                "first_valid_estimate_s":delta(self.acquire),"first_hold_distance_s":delta(self.first_hold),
                "first_search_s":delta(self.first_search),"first_search_reacquired_s":None if self.search_reacquired is None else max(0.,self.search_reacquired-self.first_search),
                "observed_follow_distance_mae_m":statistics.fmean(self.errors) if self.errors else None,
                "follow_distance_samples":len(self.errors),"fault_seen":self.fault,"state_seconds":states,"mode_seconds":modes,
                "state_changes":self.state_changes,"mode_changes":self.mode_changes,"observed_mode_switch_hold_ms":stats(self.switch_gaps_ms),"nav_terminal_counts":self.nav_results,"rows":self.rows,"runtime_groups":groups}

class RunRecorder:
    def __init__(self,root,scenario,run_kind,desired,metadata=None,clock=time.monotonic):
        self.clock=clock;self.t0=clock();self.desired=desired
        session=dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S")+"_"+safe_label(run_kind)+"_"+safe_label(scenario)+"_"+uuid.uuid4().hex[:8]
        self.path=Path(root)/session;self.path.mkdir(parents=True,exist_ok=False)
        self.session=session;self.trial=None;self.trials=[];self.seq=0;self.closed=False;self.counts={k:0 for k in SCHEMAS}
        self.files={};self.writers={}
        self.meta={"session_id":session,"scenario":scenario,"run_kind":run_kind,"created_utc":dt.datetime.now(dt.timezone.utc).isoformat(),**(metadata or {})}
        atom_json(self.path/"metadata.json",self.meta)
        for k,fields in SCHEMAS.items():
            f=(self.path/(k+".csv")).open("w",newline="",encoding="utf-8",buffering=1)
            w=csv.DictWriter(f,fieldnames=BASE+fields);w.writeheader()
            self.files[k]=f;self.writers[k]=w
        self.checkpoint()
    def record(self,kind,receive_ros,stamp,fields,frame_id=""):
        if self.closed:return
        t=self.clock()-self.t0
        if kind=="mission" and fields["tracking_enabled"] and self.trial is None:
            self.seq+=1;self.trial=Trial(f"T{self.seq:03d}",t,self.desired)
        # STOP state row belongs to trial being stopped.
        row={k:fields.get(k) for k in SCHEMAS[kind]}
        self.writers[kind].writerow({**row,"session_id":self.session,"trial_id":self.trial.id if self.trial else "",
            "elapsed_s":round(t,6),"receive_ros_s":receive_ros,"header_stamp_s":stamp,
            "receive_minus_header_ms":(receive_ros-stamp)*1000 if stamp and receive_ros else "", "frame_id":frame_id})
        self.counts[kind]+=1
        if self.trial:self.trial.observe(kind,t,row,stamp)
        if kind=="mission" and not fields["tracking_enabled"] and self.trial:self.finish(t,"tracking_disabled")
    def finish(self,t,reason):
        if self.trial is not None:
            self.trials.append(self.trial.summary(t,reason));self.trial=None
            atom_json(self.path/"trials.json",self.trials)
            self.checkpoint()
    def checkpoint(self):
        t=self.clock()-self.t0
        active=self.trial.summary(t,"in_progress") if self.trial else None
        atom_json(self.path/"session_summary.json",{"session_id":self.session,"elapsed_s":t,"rows":self.counts,"completed_trials":self.trials,"active_trial":active,"closed":self.closed})
        for f in self.files.values():f.flush()
    def close(self):
        if self.closed:return
        self.finish(self.clock()-self.t0,"recorder_shutdown")
        self.closed=True;self.checkpoint()
        for f in self.files.values():f.close()
