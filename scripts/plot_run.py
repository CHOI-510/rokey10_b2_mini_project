#!/usr/bin/env python3
"""Generate post-run plots on an analysis PC (matplotlib optional, no ROS required)."""
import argparse,csv,math,json
from collections import Counter,defaultdict
from pathlib import Path

def number(s):
    try:
        v=float(s);return v if math.isfinite(v) else None
    except (TypeError,ValueError):return None
def read(path,kind,trial):
    with (path/(kind+".csv")).open() as f:
        return [r for r in csv.DictReader(f) if not trial or r["trial_id"]==trial]
def points(rows,x,y):
    out=[]
    for r in rows:
        a,b=number(r.get(x)),number(r.get(y))
        if a is not None and b is not None:out.append((a,b))
    return list(zip(*out)) if out else ([],[])
def truthy(s):return s.lower() in ("true","1")

def main():
    p=argparse.ArgumentParser();p.add_argument("session",type=Path);p.add_argument("--trial");a=p.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out=a.session/("plots_"+a.trial if a.trial else "plots");out.mkdir(exist_ok=True)
    meta=json.loads((a.session/"metadata.json").read_text())
    title=f"{meta['run_kind']} / {meta['scenario']} / {a.trial or 'session'}"
    runtime=read(a.session,"runtime",a.trial);missions=read(a.session,"mission",a.trial);mode=read(a.session,"mode",a.trial)
    observations=read(a.session,"observation",a.trial);estimate=read(a.session,"estimate",a.trial);cmd=read(a.session,"command",a.trial)
    groups=defaultdict(list)
    for row in runtime:groups[(row["source"],row["event"])].append(row)
    fig,axs=plt.subplots(3,1,figsize=(10,9),layout="constrained");fig.suptitle(title+" — timing")
    for (source,event),rows in sorted(groups.items()):
        if event in ("frame_receive","frame_process","frame_drop"):
            # Published observation events only; unavailable/error/invalid are not output frames.
            rate_rows=rows if event!="frame_process" else [r for r in rows if r["status"] in ("positive_valid","positive_invalid","negative")]
            buckets=Counter(int(float(r["elapsed_s"])) for r in rate_rows)
            if buckets:
                xs=list(range(min(buckets),max(buckets)+1))
                axs[0].step(xs,[buckets[x] for x in xs],where="post",label=source+":"+("observation" if event=="frame_process" else event))
        if event in ("model_inference","frame_process","frame_queue_wait","tick"):
            x,y=points(rows,"elapsed_s","duration_ms")
            if x:axs[1].plot(x,y,label=source+":"+event,linewidth=.8)
        if event in ("frame_receive","frame_process","frame_queue_wait"):
            x,y=points(rows,"elapsed_s","capture_age_ms")
            if x:axs[2].plot(x,y,label=source+":"+event+" age",linewidth=.8)
        if event=="rgb_depth_pair":
            x,y=points(rows,"elapsed_s","rgb_depth_skew_ms")
            if x:axs[2].plot(x,y,label=source+": RGB-depth skew",linewidth=.8)
    axs[0].set(ylabel="observed events / 1 s")
    axs[1].set(ylabel="local duration (ms)")
    axs[2].set(xlabel="session elapsed (s)",ylabel="stamp age / skew (ms)")
    for ax in axs:
        if ax.has_data():ax.legend(loc="best",fontsize=8)
        else:ax.text(.5,.5,"No data recorded",ha="center",transform=ax.transAxes)
        ax.grid(alpha=.3)
    fig.savefig(out/"runtime_fps.png",dpi=140);plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(10,8),layout="constrained");fig.suptitle(title+" — control")
    x,y=points(mode,"elapsed_s","mode")
    if x:axs[0].step(x,y,where="post")
    axs[0].set(yticks=[0,1,2],yticklabels=["HOLD","NAV2","FOLLOW"])
    rows=[r for r in observations if r["source"]=="local" and truthy(r["usable"])]
    x,y=points(rows,"elapsed_s","distance_m")
    if x:axs[1].plot(x,y,label="usable local distance")
    desired=meta["system_config"]["tracking"]["desired_distance_m"]
    axs[1].axhline(desired,linestyle="--",label="desired distance");axs[1].set_ylabel("distance (m)");axs[1].legend(fontsize=8)
    for stream in sorted({r["stream"] for r in cmd}):
        x,y=points([r for r in cmd if r["stream"]==stream],"elapsed_s","linear_x")
        if x:axs[2].plot(x,y,label=stream,linewidth=.8)
    axs[2].set(xlabel="session elapsed (s)",ylabel="linear command (m/s)")
    if axs[2].has_data():axs[2].legend(fontsize=8)
    for ax in axs:ax.grid(alpha=.3)
    fig.savefig(out/"control_distance.png",dpi=140);plt.close(fig)
    fig,ax=plt.subplots(figsize=(7,6),layout="constrained");ax.set_title(title+" — position logs, not ground truth")
    for name,rows in [("robot pose",[r for r in runtime if r["source"]=="controller" and truthy(r["pose_valid"])]),
                      ("target estimate",[r for r in estimate if truthy(r["position_valid"])]),
                      ("fake-only synthetic truth",[r for r in runtime if r["event"]=="synthetic_target_truth"])]:
        x,y=points(rows,"x","y")
        if x:ax.plot(x,y,label=name,marker=".",markersize=2)
    ax.set(xlabel="map x (m)",ylabel="map y (m)");ax.set_aspect("equal",adjustable="datalim");ax.grid(alpha=.3)
    if ax.has_data():ax.legend(fontsize=8)
    else:ax.text(.5,.5,"No map-coordinate data recorded",ha="center",transform=ax.transAxes)
    fig.savefig(out/"map_trajectory.png",dpi=140);plt.close(fig)
    print(out)
if __name__=="__main__":main()
