# 실험 데이터 수집 (v3)
control/fake launch 에 recorder 기본 ON. 실험 폴더는 자동 생성되며 이전 결과를 덮어쓰지 않는다.

    experiments/
      runs/<UTC>_<kind>_<scenario>_<unique>/
        metadata.json          host/domain/RMW/git/config/ROS log 경로
        observation.csv       두 camera metric observation (영상 픽셀 아님)
        estimate.csv          RC카 map 위치/거리/velocity
        mission.csv           FSM phase 및 tracking enabled
        mode.csv              실제 grant HOLD/NAV2/FOLLOW 및 epoch
        search.csv            탐색 진행/예측 좌표/map ready
        health.csv            stale/fault/TF/Nav2 상태
        command.csv           nav2/follow/final velocity command
        runtime.csv           camera/input/process, model, Nav2 goal, controller timing/robot TF
        session_summary.json  5초마다 진행 상황 및 종료 checkpoint
        trials.json           STOP/정상 종료 시 완료 trial 측정 요약
        outcomes.csv          운영자 판정 입력 시 생성
        plots_T001/           선택: plot --trial T001
      unit_tests/<UTC>_unit_<unique>/test.log + summary.json
      host_profiles/<UTC>_<host>_<label>_<unique>.csv
      launch_logs/<UTC>_<host>_<role>_.../
      bags/                   선택: bag
      summaries/              선택: summarize

자동 수집 데이터는 실험 PC 로컬 파일에 쌓인다. Git ignored (삭제 아님).
중요 세션을 팀 공유 저장소/NAS로 복사. 팀원별 GPU 노트북 profile/ROS launch log도 함께 보존.

## 실행
~~~bash
./run.sh test
./run.sh build
./run.sh fake scenario:=partition_hidden
# 다른 terminal export ROS_DOMAIN_ID=179
./run.sh start
./run.sh stop
# recorder 계속 유지하며 start/stop N번: T001, T002 ...
~~~
실물: 팀이 검증한 map/vision/Nav2/gate 연결 후
~~~bash
./run.sh control run_kind:=real scenario:=wall_global
~~~
launch 출력 RUN_RECORD 경로가 세션. recorder는 read-only, raw image 토픽 구독 금지.
control 기본 run_kind=unclassified; real/fake 명시. 실제 출력 타입 확인 후 real 기동.
record:=false로 필요시 끌 수 있지만 평가 시 기본 ON.
기록은 관제 START/STOP 수신 기준. 분산 메시지의 도착 순서가 다를 수 있으므로 recorder 준비 완료
확인 후 시작. STOP 이후 몇 초 유지하여 final zero command 기록. Ctrl-C 정상 종료.
강제 전원종료 시 최종 summary 누락 가능. CSV 행 flush, summary 5초 checkpoint. 수신하지 않은 데이터 복원 불가.

## 결과 판정 및 그래프
~~~bash
RUN="experiments/runs/실제_세션명"  # 실제 경로로 변경
# STOP 후 trials.json에서 trial_id 확인
./run.sh result "$RUN" T001 success --notes "벽 너머 접근 후 거리 유지 확인"
./run.sh result "$RUN" T002 failure --notes "depth stale로 정지"
./run.sh result "$RUN" T003 invalid --notes "시험 중 사람 진입"
./run.sh plot "$RUN" --trial T001  # 분석 PC matplotlib 필요
./run.sh summarize experiments/runs --output experiments/summaries/trials.csv
~~~
outcome은 운영자 판정만 사용. STOP이나 Nav2 goal succeeded는 전체 성공을 뜻하지 않는다.
성공률 분모 success+failure, invalid/unassessed 별도. Fake와 real 분리. 모든 원본 기록 보존.

## 데이터 해석
- mode/state duration 및 first valid/hold, reacquire time은 recorder 수신 시각 기준 관측값.
- 거리 MAE는 유효 local 관측 거리와 목표 거리 차이. 독립 실측 ground truth 오차 아님.
- frame_receive: 처리 PC 수신 frame 수. frame_process: 추론·좌표변환 처리 시간 (queue wait 별도).
  model_inference: predict 호출 wall time (GPU kernel-only 시간 아님).
- frame_queue_wait: 대기 슬롯에서 소비 시작까지 monotonic ms. frame_drop: overwritten/stale_before/stale_after. rgb_depth_pair: local snapshot의 signed skew 및 validity 진단. runtime_fps.png에 수신/관측 발행/폐기 이벤트, 큐·처리 시간, stamp age/skew를 표시. 실제 발생한 FPS/폐기율은 Best Effort telemetry 유실과 구분한다.
- capture_age_ms 및 receive_minus_header_ms: 획득/ROS timestamp 차이, PC 시계 동기화 필요.
  USB webcam은 host receipt stamp. RTT 아님.
- application_payload_mbps: 수신 telemetry에 적힌 raw payload 추정. NIC traffic 또는 DDS RTT 아님.
  RuntimeMetric best-effort 유실 가능. 수신 FPS와 실제 센서 FPS 혼동 금지.
- pose_valid=false/invalid 값은 없음으로 해석. synthetic_target_truth는 Fake 합성 위치.
  실제 Homography/CTRV ground truth 별도 측정. command.csv는 속도 명령이지 물리 속도나 정지 증거 아님.
- Nav2 goal_id로 요청/accepted/cancel/reply/terminal 연결. duration은 요청 이후 monotonic elapsed.
  취소 소요는 같은 goal_id 이벤트의 timestamp 차이. switch hold p95는 관제 HOLD 관측 기간.
- recorder 시작 전에 이미 실행중이면 불완전 trial로 판정.
