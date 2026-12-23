#!/usr/bin/env python3
"""Append operator-assessed outcomes without editing measured telemetry."""
import argparse,csv,datetime,json
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument("session",type=Path);p.add_argument("trial_id");p.add_argument("outcome",choices=("success","failure","invalid"));p.add_argument("--notes",required=True);p.add_argument("--operator",default="team");a=p.parse_args()
    data=json.loads((a.session/"trials.json").read_text())
    if a.trial_id not in {t["trial_id"] for t in data}:p.error("trial not closed or unidentified; STOP first")
    file=a.session/"outcomes.csv";exists=file.is_file()
    with file.open("a",newline="",encoding="utf-8") as f:
        w=csv.writer(f)
        if not exists:w.writerow(("recorded_utc","trial_id","outcome","operator","notes"))
        w.writerow((datetime.datetime.now(datetime.timezone.utc).isoformat(),a.trial_id,a.outcome,a.operator,a.notes))
    print(file)
if __name__=="__main__":main()
