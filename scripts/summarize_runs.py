#!/usr/bin/env python3
"""Merge completed run data and last operator outcome; separate fake and real."""
import argparse,csv,json
from pathlib import Path
from collections import Counter

def main():
    p=argparse.ArgumentParser();p.add_argument("root",type=Path);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    out=[];counts=Counter()
    for path in sorted(a.root.glob("*/metadata.json")):
        directory=path.parent;meta=json.loads(path.read_text())
        if not (directory/"trials.json").is_file():continue
        labels={}
        if (directory/"outcomes.csv").is_file():
            with (directory/"outcomes.csv").open() as f:
                for row in csv.DictReader(f):labels[row["trial_id"]]=row
        for trial in json.loads((directory/"trials.json").read_text()):
            label=labels.get(trial["trial_id"],{});outcome=label.get("outcome","unassessed");kind=meta["run_kind"]
            row={"session_id":meta["session_id"],"run_kind":kind,"scenario":meta["scenario"],"trial_id":trial["trial_id"],
                **{k:trial[k] for k in ("termination","duration_s","first_valid_estimate_s","first_hold_distance_s","first_search_reacquired_s","observed_follow_distance_mae_m","follow_distance_samples","fault_seen")},
                "nav2_mode_sec":trial["mode_seconds"].get("1",0.),"follow_mode_sec":trial["mode_seconds"].get("2",0.),
                "search_phase_sec":sum(v for k,v in trial["state_seconds"].items() if k in ("SEARCH_PLAN","SEARCH_WAYPOINT","SEARCH_SCAN")),
                "switch_hold_p95_ms":trial.get("observed_mode_switch_hold_ms",{}).get("p95"),"outcome":outcome,"notes":label.get("notes","")}
            out.append(row);counts[(kind,meta["scenario"],outcome)]+=1
    fields=("session_id","run_kind","scenario","trial_id","termination","duration_s","first_valid_estimate_s","first_hold_distance_s","first_search_reacquired_s","observed_follow_distance_mae_m","follow_distance_samples","fault_seen","nav2_mode_sec","follow_mode_sec","search_phase_sec","switch_hold_p95_ms","outcome","notes")
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(out)
    for kind,scenario in sorted({(k,s) for k,s,_ in counts}):
        success=counts[(kind,scenario,"success")];failure=counts[(kind,scenario,"failure")];n=success+failure
        print(kind,scenario,"labeled denominator",n,"success rate",f"{success/n:.1%}" if n else "N/A","unassessed",counts[(kind,scenario,"unassessed")],"invalid",counts[(kind,scenario,"invalid")])
    print(a.output)
if __name__=="__main__":main()
