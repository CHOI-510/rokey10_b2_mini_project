# 모듈별 개발 계약 및 인터페이스 관리

관제·통합 담당(D)이 mini_interfaces, mini_common, mini_control, mini_bringup, mini_fake, mini_gui를 관리한다.
각 담당은 아래 주 작업 영역을 우선 수정하고, 다른 담당의 알고리즘이나 공통 인터페이스를 임의로 바꾸지 않는다.
토픽/타입/단위/프레임/공통 설정 키를 변경해야 하면 먼저 D와 합의하고 인터페이스 PR을 별도로 만든다.

| 담당 | 주 작업 영역 / 직접 수정할 파일 | 제공하는 결과 | 완료 조건 |
|---|---|---|---|
| A Vision | mini_vision/mini_vision/ 내 global_detector.py, homography.py, local_detector.py, maps/lab 보정 파일, models/{global,local}/ (가중치는 Git 제외) | TargetObservation (위치·거리·방향·confidence) | 웹캠 map + OAK-D base 좌표, 미검출·metric invalid·stale 구분 |
| B Navigation | mini_navigation/config/, launch/, maps/lab SLAM 지도 | Nav2 action 실행, /mini/cmd_vel/nav2 | map/TF, AMCL, action, remap, 접근·scan pose 실물 확인 |
| Following (B 또는 C) | mini_navigation/mini_navigation/ 내 follow_controller.py, follow_math.py | /mini/cmd_vel/follow | 로컬 거리/방향 기반 추종, stale·mode 불일치 시 0 |
| C Tracking | mini_tracking/mini_tracking/ 내 ctrv.py, search_strategy.py의 make_plan/coverage_rank | 이력·속도·방향 추정, CV/CTRV 예측, 탐색 waypoint 순위 | 예측 오차 비교, waypoint 순위 재현; 제어권이나 FSM 수정 금지 |
| D 관제·통합 | mini_interfaces, mini_common, mini_control(controller_node, mission_fsm, goal_manager, search_manager, adapters, velocity_arbiter, experiment_recorder), mini_bringup, mini_fake, mini_gui | FSM, 접근 목표, 탐색 실행, 제어권 전환, arbiter, START/STOP, GUI, 기록, launch | 계약과 제어권 고정, Fake/Real 통합 및 회귀 |

Following은 로컬 비전의 거리/방향으로 RC카를 실제 추종하는 제어 기능이고, Tracking은 관측 이력 기반
상태 추정·예측·탐색 순위 기능이다. 개념적으로 구분하며, Tracking 담당이 Following을 함께 맡는 경우에도
파일은 기존 mini_navigation 위치를 유지한다. 담당 배정은 PR 본문에 모듈/브랜치 기준으로 표기한다.

## 공통 설정 SSOT
- 원본: `mini_bringup/config/system.yaml`, `mini_bringup/config/search.yaml`. 다른 YAML/Python/launch에 같은 값을 중복 정의하지 않는다.
- 로딩: 모든 노드는 launch의 `config_file`(system.yaml), 필요 시 `search_file`(search.yaml) 경로 파라미터를 받고
  `mini_common.config.node_config(node)` 또는 `load(path)`로 dict를 읽는다. Fake는 `fake.launch.py`가 같은 system.yaml과
  `fake_partition_search.yaml`(합성 전용 override)을 넘긴다. 순수 모듈(mini_tracking, follow_math)은 dict를 인자로 받는다.
- 전 PC가 같은 커밋의 config를 사용한다. 실측값(map 토픽, waypoint, clearance 등)은 해당 담당이 값만 채우고 키 구조는 유지한다.
- 규칙 상세는 [AGENTS.md 공통 설정 SSOT](../AGENTS.md)와 동일하다. 키 추가 시 이름·자료형·단위·의미·기본값·사용 패키지를 기록한다.

### 공통 설정 키 맵
현재 코드 기준 위치다. "미등록"은 아직 공통 키가 없다는 뜻이며, 필요해지면 D 리뷰로 해당 파일에 추가한다.

| 분류 | 키 (파일) | 단위 / 비고 | 주 참조 패키지 |
|---|---|---|---|
| 로봇 | `robot_namespace` (system) | 문자열 | 문서·토픽 이름 |
| 대상 | `target_id` (system); class_name `rc_car`는 ROS_CONTRACT 고정값, 설정 키 미등록 | 문자열 | vision, control, common, fake |
| 통신 | `topics.*` (system) — 관측, 상태, mode, cmd_vel(nav2/follow/hardware/fake), map, nav_action, start/stop/set_tracking | 이름, `*_stamped` bool | 전 노드 |
| 좌표계 | `frames.map`, `frames.base` (system); camera optical frame은 미등록 (실제 TF 확인 후) | TF frame | control, vision, follow, fake |
| 모델 | `vision.global_model`, `vision.local_model` (system) | 저장소 상대 경로 | vision |
| 카메라 | `vision.rgb_topic`, `depth_topic`, `camera_info_topic`, `webcam_device`, `calibration_file`, `imgsz`, `confidence` (system) | 이름/경로, px, 0–1 | vision |
| 지도 | `planning.clearance_m`, `occupied_threshold`, `map_transient_local` (system); map yaml 경로는 미등록 (Nav2 launch 인자) | m, 0–100, bool | control, gui |
| 추종 | `tracking.desired_distance_m`, `distance_deadband_m`, `forward_bearing_limit_rad`, `kp_linear`, `kp_angular` (system) | m, rad | follow, control(FSM 접근 HOLD) |
| 속도 | `tracking.max_linear_velocity`, `max_angular_velocity` (system) | m/s, rad/s | follow, arbiter |
| 시간 | `tracking.global.timeout_sec`, `local.timeout_sec`, `local.depth_timeout_sec`, `local.max_rgb_depth_skew_sec`, `pose_timeout_sec`, `stable_frames`, `*.confidence_min` (system) | s, 개수, 0–1 | common, control, vision, follow |
| 접근 goal | `tracking.goal_update_interval_sec`, `goal_update_distance_m` (system) | s, m | control |
| 탐색 | `enabled`, `max_duration_sec`, `scan_min_frames`, `scan_dwell_sec`, `scan_headings_deg`, `waypoints`, `webcam_coverage`, `webcam_occlusions` (search) | s, 개수, deg, map m | control, tracking, gui |
| 예측 | `prediction_horizon_sec`, `max_target_speed_mps`, `history_max_age_sec` (search) | s, m/s, s | tracking, control |
| 안전 | `tracking.command_timeout_sec`, `mode_timeout_sec`, `switch_hold_sec` (system); `hardware_enabled`는 robot.launch 인자(기본 false) | s | arbiter, follow, control |

같은 의미가 둘로 나뉜 경우: `vision.confidence`(YOLO 추론 conf 하한)와 `tracking.*.confidence_min`(관측 사용 하한)은
서로 다른 단계의 값이다. 하나를 바꿀 때 다른 하나의 영향도 PR에 기록한다.

## 항상 공통 준수
- class_name=rc_car, target_id=rc_car_1. dummy는 검출될 수 있으나 추종 대상 아님.
- global: frame_id=설정의 map; position_valid=true, position.x/y in meters.
- local: frame_id=설정의 base; distance_valid=true, distance_m=수평거리 m, bearing_rad=좌측 양수 rad.
- observation header.stamp = 실제 영상 획득 시간 (노드가 추론 완료한 시각 금지).
- RGB/depth 같은 프레임 대응 검증. 깊이 stamp 따로 보존. 250x250 depth와 640x480 RGB를
  단순 리사이즈해 동일 픽셀로 간주하지 말 것. registration/intrinsics/TF 검증 필수.
- 검출 없음: 정상 processed frame인 경우 detected=false 발행. 장치 데이터가 멈췄거나
  metric 계산 미구현/확인 불가이면 invalid 또는 침묵으로 표시. NO_DETECTION과 STALE 구분.
- source별 observation만 발행. vision 노드에서 Nav2/실물 cmd_vel 발행 금지.
- QoS: 프로젝트 관측/상태는 reliable volatile (depth=10); 센서 영상은 실제 publisher에 맞춤.
- 시스템 설정은 mini_bringup/config/system.yaml, 탐색/예측 설정은 search.yaml 단일 원본. 전 PC 동일한 버전을 사용.
- 실제 하드웨어 토픽 타입, frame, domain, Discovery Server 설정은 현장 결과에 맞춰 확인.
- 모델 파일은 git에 넣지 말고 팀 공유 경로에서 복사; 모델별 모델.names 확인.
- 각 PR은 변경 담당 파일 목록, 재현 명령, fake 또는 실물 확인 여부, 로그/결과 첨부.

## 붙이기 순서
1. 공통 브랜치에서 ./run.sh build 및 test (Python 독립).
2. feat/vision, feat/navigation, feat/tracking, feat/integration 브랜치 분리.
3. own module + own test만 변경. Fake 인터페이스 형식을 그대로 준수한다.
4. 통합 담당자가 하나씩 대체. 두 카메라, Nav2를 동시에 갈아끼우지 않는다.
5. 재검증 후 merge. 실제 장비는 한 번에 한 테스트, 정지 조작 담당자 배치.

## 현재 관측 성능 이슈
이전 측정 RGB 약 2 Hz, depth 약 0.62 Hz. 0.62 Hz는 약 1.61초 간격이라
기본 0.8초 깊이 TTL을 만족하는 로컬 제어가 간헐적일 수 있다.
먼저 실제 동기화/해상도/스트림 속도 측정 및 개선. TTL을 무작정 늘리지 말고
카메라/실물 정지거리/속도에 맞춰 낮은 속도로 검증. 그러기 전 global Nav2를 우선 시연.

## v2 실험실 칸막이 추가 계약
- 3인 분담 상세는 TEAM_TASKS.md. A는 두 카메라 좌표 변환, B는 Nav2/스캔 주행/추종, C는 추적·CTRV·탐색 순위.
- B map_server 실제 /robot6/map (초기 이름 가정), OccupancyGrid frame=공통 map.
  map topic/QoS와 Nav2 namespace는 확인 후 설정. 정적 map 수신 이전 이동 금지.
- scan waypoint x/y/yaw 및 camera visibility는 현장 확인 후 채운다. 실제 search.yaml은 빈 목록.
- scan은 Nav2 Action의 위치/방향을 사용. 도착 후 minimum dwell과 새로운 로컬 negative frame
  수 확인, target 재검출 시 cancel. 팀원이 새로운 scan 모드 직접 속도 제어를 추가하지 않는다.
- SearchState(v2), RuntimeMetric(v3) 추가 외 기존 msg/Srv/Action 필드·이름 변경 없음. 전체 PC 공통 rebuild 필요.
- 실제 카메라 미탐지와 데이터 장애 구분: local stale이면 search 스캔하지 않는다.

## 모듈 간 연결 및 안전 규칙
- 공통 메시지는 mini_interfaces, 좌표계·단위·각도 부호·유효성은 ROS_CONTRACT.md를 따른다.
- Vision → 관측, Tracking → 예측·탐색 우선순위, Control → 행동·제어권 결정, Navigation/Following → 승인된 주행 명령.
- Nav2 속도 `/mini/cmd_vel/nav2`, Following 속도 `/mini/cmd_vel/follow`, 최종 `/robot6/cmd_vel`은 velocity_arbiter만 발행.
- Vision과 Tracking은 Nav2 goal이나 cmd_vel을 발행하지 않는다. CTRV 예측점은 검증된 탐색점 순위에만 사용한다.
- 기존 STOP, watchdog, command/mode TTL, stale HOLD, Nav2 취소 완료 후 전환 조건을 제거하지 않는다.
- 공통 설정/인터페이스를 바꾸면 참조 모듈 전체의 영향 범위를 PR에 기록하고 D 리뷰를 받는다.
- 실물에서 동작이 확인된 알고리즘은 공통 인터페이스에 맞춰 연결만 하고 재작성하지 않는다.

## 알려진 공통 설정 중복·하드코딩 (후속 fix PR 대상)
정적 점검(main 기준) 결과이며 이 문서 PR에서는 코드를 수정하지 않는다.

| 위치 | 내용 | 영향 | 권장 수정 (담당) |
|---|---|---|---|
| mini_vision global_detector.py:80,87, local_detector.py:102; mini_control mission_fsm.py:23; mini_common contracts.py:12,27; mini_fake fake_world.py:73 | class_name `"rc_car"` 리터럴 6곳 | 클래스명 변경 시 일부만 바뀌면 관측이 INVALID 처리 | system.yaml에 `target_class` 키 추가 후 참조 (D 키 추가 → A/D 적용) |
| mini_common contracts.py:13 | Observation dataclass 기본값 `target_id="rc_car_1"` | system.yaml `target_id`와 이중 정의, 기본값 객체가 설정 변경을 따르지 않음 | 기본값 제거 또는 생성 시 cfg 값 주입 (D) |
| mini_gui map_overlay.py:18 | `/mini/gui/map_overlay` 토픽 리터럴 | GUI 전용, 다른 모듈 영향 없음 | `topics.map_overlay` 키 추가 (D) |
| mini_gui map_overlay.py:41,45,50 | 표시 freshness 1.0 s 리터럴 | 표시 전용, 제어 영향 없음 | 기존 TTL 키 참조 여부 결정 (D) |
| mini_control search_manager.py:22 | `cfg.get("scan_min_frames",0)` 기본값 | 키 누락 시 dwell 프레임 조건이 0으로 완화 | 필수 키로 접근 또는 누락 시 오류 (D) |
| mini_common config.py | 파일 존재만 검사, 필수 키·자료형·범위 검증 없음 | 누락 키는 노드 실행 중 KeyError, 범위 밖 값은 그대로 사용 | 기존 load()에 최소 검증 추가 (D, 별도 PR) |
