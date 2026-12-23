# v2 — Partition-aware search and module contracts
- Static occupancy precheck and map-gated approach: no wall-through false distance HOLD.
- Search lifecycle moved into pure MissionFSM. Ready/wait/verify/lost/plan/waypoint/scan/exhausted states.
- Post-arrival distinct local negative frames; finite scan and generation-tagged result guard.
- CTRV/CV still ranking hints; calibrated visibility and actual navigable waypoint list; no fake real coords.
- Additive SearchState and OccupancyGrid input, GUI markers. Existing 7 interface definitions unchanged.
- Photo-inspired synthetic partition fixture, grid path/FOV/LOS and retained old fake scenarios.
- Module responsibilities: vision/coordinate, Nav2+actual following, tracking+CTRV+search ranking.
- Root and all 8 package READMEs, team tasks and model runtime docs; 57 pure/static tests.

# v3 — Validation evidence and runtime instrumentation
- Append-only per-session raw CSV, metadata, trial summaries, checkpoints,
  explicit operator outcomes and mode-separated aggregation.
- Additive RuntimeMetric interface; frame receive/process/inference timing,
  controller and Nav2 action instrumentation; synthetic truth separately labeled.
- Test reports with per-test runtime, host profiler, optional low-volume bag,
  unique launch logs, post-run graphs and shell entry points.
- Default recording ON in fake and control launches. No extra image subscriber.
- Root/package/experiment READMEs, agent evidence contract, and network guide updated.
