# 모듈별 개발 명세 및 검증 기준
공통 인터페이스와 FSM을 기반으로 기능별 독립 개발 및 검증을 수행한다.
각 모듈은 지정된 파일의 구현 범위를 준수하며, 변경 사항은 독립 PR로 검토한다.
공통 인터페이스 변경이 필요한 경우 변경 제안 및 영향 분석 후 별도 리뷰를 거친다.

## 공통 시작/협업
- 공통 파일 main 확보 → 각자 feature 브랜치. `./run.sh test`, ROS PC에서 `./run.sh build`.
- 두 카메라 학습 데이터셋/결과 그래프는 참고 자료. 실시간 검출에 필요한 것은 각각 학습된
  best.pt, model.names, 실제 영상/센서 정보. RC카/더미 구분 및 검출 confidence 검증.
- 동일 클래스 단일 RC카를 우선 설계. 추적 알고리즘은 검사된 map 위치 이력과 시간 기반.
- Fake → A 관측 → B Nav2/Follow → C 추정 개선 순서로 통합, 동시에 모든 것을 교체하지 않는다.
- 실제 시작/정지 조작권은 현장 팀원에게 부여. 하드웨어 velocity gate 승인 후 테스트.
  실제 맵/토픽/TF/camera config 책임자가 수정하고 다른 파트에 동일 yaml 공유.

| 담당 | 핵심 작업 | 브랜치 |
|---|---|---|
| A | 두 카메라 모델 추론 및 좌표변환 | feat/vision |
| B — 주행 제어 | SLAM/Nav2·접근·재탐색 스캔 주행·Follow | feat/navigation |
| C | RC카 추적 상태 추정, CTRV, 유실 시 탐색 우선순위 | feat/tracking |
| Following (B 또는 C) | follow_controller.py/follow_math.py 로컬 거리·방향 추종 | 배정 담당 브랜치 |
| D — 관제·통합 | interface/FSM/제어권/bringup/fake/GUI 및 기본 구현 | feat/integration |

## 공통 설정 참조 (모든 담당)
- 공통 값은 mini_bringup/config/system.yaml, search.yaml에서만 읽는다. 키 위치는
  [TEAM_CONTRACT.md 공통 설정 키 맵](TEAM_CONTRACT.md#공통-설정-키-맵).
- 예: 추종 목표 거리를 바꾸려면 follow 코드가 아니라 `tracking.desired_distance_m`을 바꾸고,
  이 값을 쓰는 Follow, FSM 접근 HOLD, GUI/평가 코드 영향을 PR에 기록하며 D 리뷰를 받는다.
- 기존 키가 없을 때만 키를 추가(이름·자료형·단위·의미·기본값·사용 패키지 기록). 모듈 내부 튜닝값은 공통화하지 않는다.
- 다른 모듈의 하드코딩을 발견하면 위치와 권장 수정만 기록하고 별도 fix PR로 분리한다.

## A — 두 카메라 검출/좌표 변환
- 주 작업 영역: mini_vision. 고정 웹캠/OAK-D 모델 학습·추론, YOLO 검출, RGB-Depth 동기화와 거리 측정,
  Homography/카메라 좌표 변환, 위치·거리·방향·confidence 계산. RTX 4070 노트북은 USB 웹캠으로 global,
  RTX 3060 노트북은 TurtleBot4 OAK-D 영상을 받아 local 비전을 실행한다. Nav2 goal, cmd_vel 발행 금지.
- 공통 키: `vision.*`, `topics.global_observation/local_observation`, `frames.*`, `target_id`, `tracking.global/local.*`.
- 수정: mini_vision/mini_vision/global_detector.py, homography.py, local_detector.py;
  maps/lab/webcam_calibration.yaml, calibration_points.csv.
- 학습: models/global/best.pt, models/local/best.pt. 각자 모델.names에 rc_car와 dummy 확인.
  모델 2개를 공통 한 개로 강제하지 않는다. class id 숫자 고정 금지.
- 웹캠: 영상 → YOLO → RC카 bbox 바닥 접촉점 → Homography → map x/y (m).
- 로컬: OAK-D RGB → YOLO → 대응 registered depth 및 CameraInfo → 카메라 optical 좌표 →
  획득 시각 TF base x/y → 수평 거리/각도. RGB 640×480와 depth 250×250 단순 resize 정합 금지.
- 출력: /mini/vision/global/observation, /mini/vision/local/observation. 동일 TargetObservation.
- 실제 처리했고 RC카 없음일 때만 detected=false. metric invalid는 detected=true,+valid=false;
  처리 실패/토픽 단절은 새 frame처럼 위조하지 않음. timestamp는 획득 시각.
- 실제 지도에서 웹캠 유효 FOV, 가려진 영역을 검증해 B/C에 전달. 지도 벽만으로 높은 카메라
  가림 여부를 단정하지 않는다.
- 완료 기준: 모델 둘 다 가동, known point 오차 측정, 올바른 frame/단위/time, dummy 미추종,
  true/false/invalid 메시지 예시 및 실제 카메라 RGB/depth Hz 기록.
- 의존: B의 실제 map; 그 전에도 픽셀 검출/로컬 base 변환과 fake sample로 구현 가능.
- C가 모델 결과 검수/실행 성능 측정을 도울 수 있으나 A 파일 동시 편집 금지.

## B — SLAM / Nav2 / 주행 추종
- 주 작업 영역: mini_navigation. SLAM 지도, Odometry/LiDAR/IMU 확인, AMCL, map→odom→base_link TF 검증,
  Nav2 경로/costmap, 관제 지정 목표까지 이동. TurtleBot4/ROS 2 기존 SLAM·AMCL·EKF·Nav2를 재구현하지 않는다.
- Following(follow_controller.py, follow_math.py)은 B 기본 배정이며, Tracking 담당이 함께 맡으면 C가 수정한다. 위치는 유지.
- 공통 키: `topics.nav_action/nav_cmd/follow_cmd/map/mode`, `frames.*`, `planning.*`, `tracking.desired_distance_m` 등 추종·속도·TTL 키.
- 수정: mini_navigation/config, launch, follow_math.py, follow_controller.py;
  maps/lab/map.yaml + map.pgm. search.yaml에 실측 waypoint/heading 입력 (A/C와 합의).
- 입력: LiDAR/odom/TF, map 및 controller의 NavigateToPose Goal, 로컬 관측 및 ControlState.
- 출력: 정적 OccupancyGrid, map/base TF, Nav2 action result/cancel,
  /mini/cmd_vel/nav2와 /mini/cmd_vel/follow. 실제 /robot6/cmd_vel 직접 발행 금지.
- SLAM 외벽·칸막이 map화, 지도 저장, AMCL 및 goal/cancel 확인.
- 목표 좌표 접근은 Nav2, 탐색점(x/y/yaw) 이동 및 회전 정렬도 Nav2. FSM이 도착/scan dwell 관리.
- 추종은 로컬 거리/방향 오차 기반 P/필요시 PID. 가까우면 정지, 멀면 전진, 방향 오차 시 회전;
  RC카 실제 속도와 센서 지연에 맞게 제어 파라미터 조정. Mode != FOLLOW 또는 stale면 0.
- 완료: goal/cancel, 벽 반대편 접근, heading 정렬, 정지/움직임/재이동 추종, timeout, remap 검증.
  실제 footprint/통로 폭/정지 거리 기록. map topic/frame/type/QoS/Nav2 action 및 속도 type 확인.
- 별도 search FSM/CTRV 구현 금지. C는 탐색점 순위, B는 관제가 보낸 pose 실행만.

## C — RC카 상태 추적 / 예측 / 탐색 전략 (제어권 아님)
- 주 작업 영역: mini_tracking. 위치·이동 이력, 속도·방향 추정, CV/CTRV 예측, 유실 시 재탐색 후보와 waypoint 우선순위.
- 공통 키: search.yaml `prediction_horizon_sec`, `max_target_speed_mps`, `history_max_age_sec`, `waypoints`, `webcam_*`, `scan_headings_deg`.
- 수정: mini_tracking/mini_tracking/ctrv.py, search_strategy.py; 독립 알고리즘 및 테스트.
  new standalone pure algorithm module/test within mini_tracking는 자기 브랜치에 추가 가능. controller_node.py,
  MissionFSM, SearchManager generation/arrived/goal lifecycle, Nav2Client, arbiter 직접 수정 금지.
- 입력: A의 map 위치 또는 획득 시각 TF 기반 map 변환된 local 이력
  (t sec, x/y m, source). camera source 전환의 좌표 점프/잘못된 관측 제외.
- MotionHistory.add(t,x,y,source), estimate(now)->None 또는 x,y,vx,vy,velocity_valid,
  predict(now)->None 또는 (x,y) 계약 유지. 1점 마지막 위치, 2점 CV, 3점 이상 충분한 이동/회전 정보가 있을 때 CTRV (그 외 CV).
  필요시 이동 평균/Kalman 비교. 짧은 예측 horizon, 만료 TTL, 물리 속도 상한 유지.
- 기존 기본 구현을 그대로 쓰고 비교 테스트부터 가능. RC카 처음 안 보이는 경우 이력 없음이 정상.
- mini_tracking.search_strategy.make_plan(cfg,robot,prediction,global_negative,grid) -> list[ScanPose].
  각 ScanPose(waypoint_id, zone, goal=(map x,y,yaw rad)); 위험/미검증 점 생성 금지.
  카메라 유효 negative + 실제 검증 사각지대 → blind 먼저, 예측 근접/경로 거리 비교.
  Waypoint 좌표/heading은 A,B가 실제 맵/시야 검증한 목록만 쓰며 C가 현장과 함께 선택.
- 완료: 동일 시계열에서 last/CV/CTRV 예측 오차 비교, 모서리 회전·유실·재탐지 검증,
  테스트 결과/실험 CSV, 순위 재현성. 안전 목표점은 관제/지도가 필터링, 실제 모션은 B.
- 비전 및 추적 모듈의 경계는 샘플 영상의 검출 결과와 프레임 주기로 검증한다.
  추적 알고리즘 비교는 기존 baseline을 기준으로 수행한다.

## D — 시스템 통합 및 공통 모듈 관리
- 주 작업 영역: mini_control, mini_common, mini_interfaces, mini_bringup, mini_fake, mini_gui.
  FSM, 모듈 간 데이터/실행 순서, 접근 목표점, 탐색·재탐색 실행, Nav2/Following 제어권 전환, velocity arbiter,
  START/STOP·안전 정지, GUI·모니터링, 실험 기록, 통합 launch, Fake/Real 통합 검증. 공통 설정 키 추가·변경 리뷰.
- mini_interfaces, mini_common, mini_control FSM/controller/goal/SearchManager/Nav2 adapter/gate,
  mini_bringup/, 루트 run.sh, mini_fake, mini_gui. 기존 공통 인터페이스 호환 유지.
- 실제 지도, 보정값, Waypoint, topic 및 QoS는 팀원 A/B/C가 같은 yaml을 공유하며 값만 채움.
- team test 순서: stationary local → stationary global behind partition → both hidden scan
  → moving follow → loss reacquire. 문제가 생기면 해당 파트만 교체; 공통 FSM 무단 변경 금지.
- 각 변경 PR에 파일 범위, 재현 명령, 실제 확인 여부, 테스트 로그, 알려진 제약 기록.

## 실험 데이터 및 검증 증적
A: frame_receive/frame_process hook 유지; local 실제 predict 구현 시 model_inference 타이밍.
실제 RGB/Depth FPS, size/encoding, skew, GPU profile 보존.
B: Nav2 request/terminal/cancel 및 final command, map TF pose recorder 확인. real kind 명시,
실물 정지 여부 독립 확인. C: 관측/속도/예측 위치 기록 확인, CTRV ground truth 별도 측정.
공통: START→STOP마다 trial_id 및 scenario/모델/성공 기준 notes. test.log, summary.json,
RUN_RECORD 경로 PR 본문에 포함. 기존 AGENTS와 README 로그 계약 유지. Fake/real 데이터 분리.
