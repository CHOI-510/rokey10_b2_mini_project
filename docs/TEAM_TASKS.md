# 팀원 3명 상세 작업 인수인계 (팀장 목~일 부재)
팀장이 공통 인터페이스와 FSM 통합 판을 출발 전에 고정해 놓는다. 팀원은 자기 파일만 작업.
목~일에 팀장 승인을 기다리지 않아도 공통 계약에 맞는 구현/검증 가능. 충돌 없는 담당별 독립 PR.
새 인터페이스 변경은 되도록 금지; 정말 불가피할 때 변경 제안 문서만 남기고 합의 후 적용.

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
| A | 두 카메라 모델 추론 및 좌표변환 | feature/vision-coordinate |
| B (Nav2 희망자) | SLAM/Nav2·접근·재탐색 스캔 주행·Follow | feature/navigation-follow |
| C | RC카 추적 상태 추정, CTRV, 유실 시 탐색 우선순위 | feature/target-tracking |
| 팀장 | interface/FSM/제어권/bringup/fake/GUI 및 기본 구현 | main/통합 골격 |

## A — 두 카메라 검출/좌표 변환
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
- 수정: mini_control/mini_control/ctrv.py; search_manager.py 중 make_plan/coverage_rank.
  new standalone pure algorithm module/test는 자기 브랜치에 추가 가능. controller_node.py,
  MissionFSM, SearchManager generation/arrived/goal lifecycle, Nav2Client, arbiter 직접 수정 금지.
- 입력: A의 map 위치 또는 획득 시각 TF 기반 map 변환된 local 이력
  (t sec, x/y m, source). camera source 전환의 좌표 점프/잘못된 관측 제외.
- MotionHistory.add(t,x,y,source), estimate(now)->None 또는 x,y,vx,vy,velocity_valid,
  predict(now)->None 또는 (x,y) 계약 유지. 1점 마지막 위치, 2점 CV, 3점 이상 CTRV.
  필요시 이동 평균/Kalman 비교. 짧은 예측 horizon, 만료 TTL, 물리 속도 상한 유지.
- 기존 기본 구현을 그대로 쓰고 비교 테스트부터 가능. RC카 처음 안 보이는 경우 이력 없음이 정상.
- Search make_plan(cfg,robot,prediction,global_negative,grid) -> list[ScanPose].
  각 ScanPose(waypoint_id, zone, goal=(map x,y,yaw rad)); 위험/미검증 점 생성 금지.
  카메라 유효 negative + 실제 검증 사각지대 → blind 먼저, 예측 근접/경로 거리 비교.
  Waypoint 좌표/heading은 A,B가 실제 맵/시야 검증한 목록만 쓰며 C가 현장과 함께 선택.
- 완료: 동일 시계열에서 last/CV/CTRV 예측 오차 비교, 모서리 회전·유실·재탐지 검증,
  테스트 결과/실험 CSV, 순위 재현성. 안전 목표점은 관제/지도가 필터링, 실제 모션은 B.
- A가 모델 inference까지 연결이 어렵다면 C가 단독 샘플 영상 YOLO 결과/프레임 주기 검수 지원.
  파일 분리 협의 후 개발. CTRV 구현이 늦어도 현재 baseline으로 통합 가능.

## 팀장 고정 판 (부재 시 수정 최소화)
- mini_interfaces, mini_common, mini_control FSM/controller/goal/Nav2 adapter/gate,
  mini_bringup/run.sh, mini_fake, mini_gui. 기존 공통 인터페이스 호환 유지.
- 실제 지도, 보정값, Waypoint, topic 및 QoS는 팀원 A/B/C가 같은 yaml을 공유하며 값만 채움.
- team test 순서: stationary local → stationary global behind partition → both hidden scan
  → moving follow → loss reacquire. 문제가 생기면 해당 파트만 교체; 공통 FSM 무단 변경 금지.
- 각 변경 PR에 파일 범위, 재현 명령, 실제 확인 여부, 테스트 로그, 알려진 제약 기록.

## v3 — 부재 중 데이터 증적
A: frame_receive/frame_process hook 유지; local 실제 predict 구현 시 model_inference 타이밍.
실제 RGB/Depth FPS, size/encoding, skew, GPU profile 보존.
B: Nav2 request/terminal/cancel 및 final command, map TF pose recorder 확인. real kind 명시,
실물 정지 여부 독립 확인. C: 관측/속도/예측 위치 기록 확인, CTRV ground truth 별도 측정.
공통: START→STOP마다 trial_id 및 scenario/모델/성공 기준 notes. test.log, summary.json,
RUN_RECORD 경로 PR 본문에 포함. 기존 AGENTS와 README 로그 계약 유지. Fake/real 데이터 분리.
