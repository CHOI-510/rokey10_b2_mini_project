# Verification (do not confuse Python tests, ROS fake and real robot)
1. ./run.sh test: pure contracts, decision priority, age/confidence/class filtering, follow math,
   goal throttling, timeout gate, motion prediction, search score/order/dwell.
2. ROS fake: ./run.sh build; ./run.sh fake scenario:=handoff; in second terminal export
   ROS_DOMAIN_ID=179; ./run.sh start. Watch /mini/control/state, /mini/control/mode,
   /mini/fake/cmd_vel and /mini/target/estimate. Stop, verify zero. No real robot output.
   Scenarios global_only/local_only/handoff/loss_reacquire/lost. Restart fake between scenarios.
3. ROS fake fault: kill fake_world (no observations), kill controller (mode lease expires),
   stop during NAV2 and FOLLOW; validate zero /mini/fake/cmd_vel after configured timeout,
   no old NAV2 action active before new FOLLOW, bounded waypoint scan, no tracking dummy.
4. Real stationary tests first: global only, local only, both visible; standoff and target position
   error (truth measured independently); move at low speed in clear controlled area.
5. Real moving: follow straight, turn, stop/restart; local→global, global→local, both lost→scan→reacquire.
   Test camera timeout and communication stop, not just happy path; operator ready to stop.
6. Repeat 10 times per agreed scenario. Save rosbag /mini/vision/* /mini/control/* /mini/target/estimate
   /mini/cmd_vel/* and actual odom/TF; log success/failure, time to acquire, map error, distance MAE,
   mode switch latency, search time, stop latency. Add predicted-position error against independent data.
No assertion of 10/10 success without physical trials. Compare no prediction / CV / CTRV on same path.

## v2 partition matrix
- partition_hidden: both negative + validated static map → SEARCH_PLAN / WAYPOINT. Nav2 map route
  goes around peninsula; scan direction obtains local view; cancel search then follow/hold.
- partition_global: fixed webcam sees RC across partition; no false HOLD based on Euclidean distance.
- partition_loss: continuous synthetic moving target around corner; confirm loss/reacquire if observed.
- Unit tests geometry wall/unknown/rotated origin, valid standoff, path around wall, fake local FOV,
  occupancy exclusion, blind spots inside footprint, no map, no local frame, positive invalid,
  plan generation tag, two distinct frames after arrival, exhaustion, reacquisition, CTRV hint.
- ROS action cancellation must be tested in fake runtime: stop mid-goal, new target mid-search,
  action rejected/aborted, delayed cancel. Controller timeout should HOLD and fault when unresolved.
- Real: mark actual map reachable waypoints and confirm per-heading correct yaw and view;
  record each scenario >=10 repeats if time. Move RC car by agreed low speed in a supervised area.

## v3 evidence rule
Each unit invocation logs unique experiments/unit_tests run (case durations/result).
Fake/control default record ON: confirm RUN_RECORD, repeated START/STOP gives Txxx. Preserve
metadata/config, raw CSV, trials.json, operator outcome, optional plots. GPU profile separate UTC CSV.
Local hook unimplemented: unavailable event and no fake valid observation. ROS message transport,
actual action cancellation and physical motion tests MUST be run on Jazzy. Unit checks unique
folders, repeated trial, interrupted trial, unassessed outcome, duration, distinct observation MAE,
missing values, ongoing checkpoint. Fake/real success rates remain separated.

## mini_tracking 패키지 분리 회귀
- ./run.sh test: 기존 tests 유지 + tracking 독립 import, 호환 import, 후보 순위 및 package dependency 확인.
- Jazzy: ./run.sh build; source install/setup.bash; ros2 pkg prefix mini_tracking; ./run.sh fake scenario:=partition_hidden. 기존 controller/Follow/arbiter/Recorder 및 START/STOP 사용.
- 실제 장치, map, 각 카메라, Nav2는 별도 검증. 확률 분포/동적 재순위는 후속 전략 개발 범위.

## 최신 프레임 처리 및 영상 지연 검증
- ./run.sh test: 기존 70개 회귀와 latest slot overwrite, 동시 생산/소비, 종료, TTL, mocked adapter의 timestamp/negative/stale/unavailable, recorder metric 증적 테스트.
- Jazzy: ./run.sh build; 카메라 가동 후 정지 상태에서 ros2 topic info -v로 RGB subscription 호환 확인. 각 stream hz/bw 순차 측정.
- 실제 model/보정 및 local hook 검증 후 수신 rate, publish rate, queue wait p95, capture age, skew, drop status를 비교. 느린 inference/frame 단절 시 오래된/위조 negative 관측 발행 금지. 기존 HOLD와 command gate 동작 별도 확인.
- STOP/종료 후 노드/worker/camera 리소스, recorder CSV와 trial summary/plot 확인. 카메라 드라이버 blocking 및 GPU 장기 추론 종료 시간은 실제 환경에서 점검.
