# mini_control — 관제 판 / C의 추적 모듈
- 팀장 고정: controller_node, mission_fsm, target_manager, goal_manager, adapters/nav2_client,
  velocity_arbiter, gate_math. ROS 연결과 상태/제어권 소유.
- 팀원 C 수정 가능: ctrv.py의 MotionHistory, search_manager.py의 make_plan/coverage_rank,
  별도 추정 알고리즘/테스트. SearchManager lifecycle/tag/scan dwell은 고정.
- 입력: 두 TargetObservation, map OccupancyGrid, map→base TF, Nav2 status.
- 출력: TargetEstimate, MissionState, SearchState, ControlState, HealthState, NavigateToPose Goal.
- CTRV: add(t,x,y,source), estimate(now), predict(now). 기존 signature 유지, 위치 힌트만 반환.
- 검색: ScanPose(waypoint_id,zone,goal=(x,y,yaw)); 검증 목록에서만 순서 선택. scan pose로 Nav2.
- 로컬 negative 후 탐색, scan 도착 이후 2개 distinct negative 확인, 탐지 시 cancel.
- /mini/cmd_vel/{nav2,follow} → arbiter → 승인 시 hardware 단일 출력.
```bash
./run.sh test
./run.sh control
./run.sh start
./run.sh stop
```
팀장 부재 시 FSM 대신 담당 추적 함수 교체. docs/ARCHITECTURE.md와 TEAM_TASKS 참고.

## V3 experiment recorder
mini_experiment_recorder auto-starts in control/fake, reads states/observations/diagnostics, writes
experiments/runs unique CSV + trials.json. No motion publisher or raw video subscription.
Controller timer and Nav2 action events instrumented. run_kind:=real explicit for verified hardware,
default unclassified. record:=false only explicit non-evaluation use. See experiments/README.md.
