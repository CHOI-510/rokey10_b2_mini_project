# mini_control — 통합관제 및 제어권 관리
- 공통 통합 모듈: controller_node, mission_fsm, target_manager, goal_manager, adapters/nav2_client,
  velocity_arbiter, gate_math. ROS 연결과 상태/제어권 소유.
- 추적 알고리즘은 [mini_tracking](../mini_tracking/README.md)으로 분리. controller는 MotionHistory를, SearchManager는 순위 계산 함수를 호출한다. SearchManager lifecycle/tag/scan dwell 및 제어권은 기존 그대로.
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
추적 알고리즘은 FSM 및 제어권 계약을 유지한 상태에서 독립적으로 교체·검증한다. docs/ARCHITECTURE.md와 TEAM_TASKS.md 참고.

## V3 experiment recorder
mini_experiment_recorder auto-starts in control/fake, reads states/observations/diagnostics, writes
experiments/runs unique CSV + trials.json. No motion publisher or raw video subscription.
Controller timer and Nav2 action events instrumented. run_kind:=real explicit for verified hardware,
default unclassified. record:=false only explicit non-evaluation use. See experiments/README.md.

## 공통 연동 계약
FSM, 노드 연결 및 각 상태 토픽은 [시스템 README](../README.md#architecture)와 [상세 ROS 계약](../docs/ROS_CONTRACT.md)을 따른다.
