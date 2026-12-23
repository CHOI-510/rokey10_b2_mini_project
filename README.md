# RC카 자율 탐색 및 추종 로봇 — mini_project

**ROKEY 10기 B-2 Mini Project** · TurtleBot4 · ROS 2 Jazzy · Python · Nav2 · SLAM · YOLO · CV/CTRV

고정 웹캠과 로봇 RGB-D 카메라의 인식을 결합하여 사각지대에 있는 RC카를 탐색하고, 정적 지도 기반으로 접근한 후 목표 거리를 유지하며 추종하는 단일 이동로봇 관제 시스템이다.

![ROS 2 노드 구성도](docs/readme_assets/nodes.svg)

> **검증 범위:** 독립 Python 테스트 82/82 PASS. 실제 ROS 빌드·센서 보정·Nav2·실물 주행은 검증 필요. 학습 모델, 실물 지도 및 실제 waypoint 좌표는 별도 준비한다. [검증 보고서](docs/VALIDATION.md)

**목차:** [프로젝트 개요](#overview) · [개발 분담](#roles) · [시스템 아키텍처](#architecture) · [패키지 구성](#packages) · [설치 및 Fake](#setup) · [실물 통합](#bringup) · [인터페이스](#interfaces) · [검증](#validation) · [실험 기록](#experiments)

<a id="overview"></a>
## 0. 목표와 실제 환경
외곽 및 내부 판지 칸막이가 있는 실험 공간에서 왼쪽 TurtleBot4가 벽 반대편 RC카를 찾아
목표 거리까지 접근하고, RC카가 움직이면 다시 따라가는 프로젝트다. 현재 기본 제어는 목표보다 가까운 대상에서 후진해 거리를 복원하지 않고 정지한다. 외부 고정 웹캠과
로봇 OAK-D 모델은 각각 학습/검출한다. RC카만 추적하며 dummy는 오검출 방지 클래스다.
별도 동적 장애물 회피 및 RMF는 범위 외지만 **실제 칸막이는 SLAM 정적 점유 지도에 포함**하고
Nav2의 기본 costmap 및 로봇 기본 안전 기능은 유지한다.
실험 공간의 실제 크기, 웹캠 시야, SLAM 좌표, RC카 속도는 미확정이다. Fake 지도는 합성 테스트용이다.

<a id="roles"></a>
## 1. 모듈별 개발 책임 및 인터페이스
| 역할 | 주 작업 파일 | 결과물/연결 |
|---|---|---|
| D — 시스템 통합 및 관제 | mini_interfaces, mini_common, mini_control/mini_control/ 내 controller_node.py, mission_fsm.py, goal_manager.py, adapters/, velocity_arbiter.py, mini_bringup, mini_fake, mini_gui | 공통 계약·FSM·제어권·Fake·통합 테스트를 먼저 고정 |
| A — 비전 및 좌표 변환 | mini_vision/mini_vision/ 내 global_detector.py, local_detector.py, homography.py, maps/lab 보정 파일 | 웹캠 YOLO + Homography → map 관측 / OAK-D YOLO + Depth/TF → base 관측 |
| B — SLAM·Nav2·주행 제어 | mini_navigation/launch/, config/, mini_navigation/mini_navigation/ 내 follow_math.py, follow_controller.py, 실제 map | SLAM·AMCL·Nav2 action·속도 remap, 접근·탐색 pose 실행·거리/각도 추종 |
| C — 상태 추적·예측·탐색 | mini_tracking/mini_tracking/ 내 ctrv.py, search_strategy.py의 make_plan/coverage_rank + 담당 실험 | 관측 이력→CV/CTRV, 예측 검증, 탐색 waypoint 순위와 스캔 heading 제안 |

Following(follow_controller.py, follow_math.py)은 B 기본 배정이며 Tracking 담당이 함께 맡을 수 있다. 파일 위치는 mini_navigation으로 유지한다.

비전 모듈은 대상 검출 및 좌표 변환, 주행 모듈은 접근·스캔·연속 추종, 추적 모듈은
상태 추정 및 탐색 우선순위를 담당한다. 시스템 통합 모듈의 FSM이 각 모듈의 실행 순서와
제어권을 관리한다. 알고리즘 모듈은 공통 인터페이스를 준수하며 독립적으로 검증한다.
CTRV는 위치 가설과 탐색 우선순위를 제공하며 모터 제어권은 갖지 않는다.
공통 파일 및 인터페이스 변경은 별도 리뷰를 거쳐 적용한다.
**공통 설정 SSOT:** 여러 모듈이 쓰는 값(토픽, frame, target, 모델/카메라 경로, 추종 거리, 속도 상한, TTL, 탐색·예측)은
[system.yaml](mini_bringup/config/system.yaml)과 [search.yaml](mini_bringup/config/search.yaml)에만 정의하고, launch의
`config_file`/`search_file` 파라미터와 `mini_common.config`로 읽는다. 코드·다른 YAML·launch에 중복 정의하거나 하드코딩하지 않는다.
키 위치와 추가/변경 절차는 [공통 설정 키 맵](docs/TEAM_CONTRACT.md#공통-설정-키-맵)과 [AGENTS.md](AGENTS.md)를 따른다.

상세 계약: [개발 계약](docs/TEAM_CONTRACT.md), [모듈별 구현·합격 기준](docs/TEAM_TASKS.md), 각 패키지 README. 브랜치: feat/vision, feat/navigation, feat/tracking, feat/integration. 공통 계약은 별도 리뷰 없이 변경하지 않는다.

<a id="architecture"></a>
## 2. 시스템 아키텍처 및 동작 흐름

### 2-1. 시스템 데이터 흐름

![인터페이스 및 제어권 구조도](docs/readme_assets/interfaces.svg)

관측·제어·진단 경로를 분리한다. 비전과 추적 알고리즘은 최종 속도를 발행하지 않는다. Nav2와 Follow는 각각 독립적인 속도 토픽을 사용하고, 실제 제어권은 mini_controller가 발행한 ControlState 및 단일 arbiter에 의해 결정된다.

### 2-2. 전체 알고리즘
```mermaid
flowchart TD
  W[외부 웹캠 YOLO] --> H[Homography / map]
  O[OAK-D YOLO] --> D[동기화 Depth / base]
  H --> C[Target Manager / Mission FSM]
  D --> C
  S[SLAM 정적 map + TF] --> C
  C --> P[공통 지도 접근점 계산]
  C <-->|Python API| T[mini_tracking: CTRV / Waypoint 순위]
  C --> Q[SearchManager: 스캔 실행]
  C -->|ControlState FOLLOW| F[Local Follow 제어]
  D -->|TargetObservation 원본| F
  P --> N[Nav2 NavigateToPose]
  Q --> N
  N --> V[Velocity Arbiter / Watchdog]
  F --> V
  C -->|ControlState| V
  V --> R[TurtleBot4 또는 격리 Fake]
  C --> G[GUI / RViz / Log]
```

- 로컬 안정 탐지: 카메라 획득 시각 TF로 map 위치를 얻고, 정적 지도에서 벽과 주행 통로를
  확인한 뒤 근거리 추종한다. 직선 통로가 막혀 있으면 Nav2 접근으로 전환한다.
- 웹캠만 안정 탐지: 물체 중심을 직접 목표로 하지 않고 정적 지도에서 여유 거리와 시야가 확보된
  접근 후보를 골라 Nav2로 이동한다. 벽 너머의 단순 유클리드 거리로 HOLD 판정하지 않는다.
- 미탐지: 유효한 로컬 negative 프레임이 있어야 스캔 시작. 양쪽 stale/잘못된 데이터는 탐색 명분이
  아닌 WAIT_SENSOR. 불확실한 positive는 VERIFY_TARGET. 최근 관측 이력이 있으면 CTRV/CV를
  이용해 유효 Waypoint 순서를 정한다. 첫 탐색은 예측 없이 시작한다.
- 각 Pose 도착 후 Nav2 결과 확인 → HOLD dwell + 도착 이후 서로 다른 로컬 negative 프레임 2개
  확인 → 다음 방향. 탐지되면 대기/탐색 Goal 취소, 결과 종료 확인 후 접근/추종.
- 유한한 스캔 목록·시간 제한, 소진 시 SEARCH_EXHAUSTED 정지; 다시 탐지되면 접근, 운영자가
  stop/start 하면 새 탐색. Map/TF가 없으면 WAIT_MAP/WAIT_NAV 정지. STOP 항상 우선.

### 2-3. FSM 및 재탐색 시나리오

![FSM 및 재탐색 플로우차트](docs/readme_assets/fsm.svg)

| FSM 상태 | 조건 / 동작 | 요청 모드 |
|---|---|---|
| IDLE / FAULT | 운영자 비활성화 / 래치된 장애 | HOLD |
| WAIT_SENSOR / VERIFY_TARGET | fresh negative 부족 / positive 불확실 | HOLD |
| WAIT_MAP / WAIT_NAV / WAIT_APPROACH | 지도·TF·Nav2 미준비 / 접근점 없음 | HOLD |
| WAIT_TARGET | 탐색 비활성 | HOLD |
| GLOBAL_APPROACH | global 위치 또는 벽으로 차단된 local 위치에 대해 접근점 선택 | NAV2 |
| LOCAL_FOLLOW | 안정적 local metric, 정적 지도와 통로 검증 | FOLLOW |
| HOLD_DISTANCE | 현재 map 거리 <= 목표 거리 + deadband 및 LOS 만족 (뒤로 물러나지 않음) | HOLD |
| TARGET_LOST / SEARCH_PLAN | 유실 또는 미탐지 / 검증 탐색점 순위 계산 | HOLD |
| SEARCH_WAYPOINT | 접근 가능한 검증 waypoint 및 yaw로 이동 | NAV2 |
| SEARCH_SCAN | 도착 후 dwell 및 새로운 negative 프레임 확인 | HOLD |
| SEARCH_EXHAUSTED | 탐색 목록 또는 제한 시간 소진 | HOLD |

Actual ControlState는 FSM의 요청 모드와 다를 수 있다. Goal 수락/종료, 취소 및 HOLD 전환을 확인한다.

### 2-4. 제어권 전환 시퀀스

~~~mermaid
sequenceDiagram
    participant G as Global detector
    participant L as Local detector
    participant C as Controller
    participant N as Nav2
    participant F as Follow
    participant A as Velocity arbiter
    G->>C: TargetObservation(map)
    C->>N: NavigateToPose(stand-off)
    N-->>C: accepted
    C->>A: ControlState(NAV2)
    N->>A: cmd_vel/nav2
    L->>C: Two distinct usable local observations
    Note over L,C: Map and camera-time TF valid; safe direct corridor; FSM requests FOLLOW
    C->>N: cancel goal
    C->>A: ControlState(HOLD)
    A->>A: Clear prior command; output zero
    N-->>C: terminal result
    Note over C,A: HOLD elapsed (measured from entry) + terminal result; re-evaluate FOLLOW conditions
    C->>A: ControlState(FOLLOW)
    C->>F: ControlState(FOLLOW)
    L->>F: Local observation(distance, bearing)
    F->>A: cmd_vel/follow
    Note over A: Only granted stream + TTL + clamp
~~~

### 2-5. 실행 장비 및 배치

![실행 장비 및 네트워크 배치도](docs/readme_assets/deployment.svg)

| 실행 장비 | 역할 (권장 배치) |
|---|---|
| TurtleBot4 | OAK-D RGB-D, LiDAR, odometry, TF, 최종 velocity arbiter(실물 검증 필요) |
| RTX 4070 노트북 | USB 고정 웹캠, global YOLO, 관제 (mini_tracking 라이브러리 포함), GUI, recorder; Nav2/측위는 CPU 여유에 따라 배치 |
| RTX 3060 노트북 | OAK-D RGB-D 수신, local YOLO/좌표 변환, Follow |
| Wi-Fi | 같은 ROS_DOMAIN_ID 및 호환 DDS 설정, 시계 동기화. 도메인 분리는 Wi-Fi 대역폭 분리가 아님 |

카메라 연결 배치는 위와 같이 고정한다. 관제·Nav2·GUI 배치는 실측 부하를 보고 조정할 수 있다. 고정 웹캠 원본은 직접 연결된 PC에서 처리하고 OAK-D는 단일 추론 노드 수신을 권장한다. 영상의 실제 크기/encoding/FPS, depth 정합, GPU 부하와 NIC Mbps를 실측한다. [영상 처리 및 네트워크 가이드](docs/VISION_NETWORK.md).

#### 최신 프레임 우선 처리
```mermaid
flowchart LR
  A[USB 수신 스레드 / RGB 콜백] --> B[LatestFrameBuffer - 대기 1개]
  B --> C[단일 추론 작업자]
  C --> E[기존 좌표변환 / TargetObservation]
  B -. 덮어쓰기 .-> D[frame_drop 진단]
  C -. 대기시간 / 경과시간 / 시각차 .-> R[RuntimeMetric → Recorder]
```
고정 웹캠은 capture thread와 기존 10 Hz 추론 timer를 분리한다. OAK-D RGB는 subscriber KEEP_LAST 1 및 단일 worker로 처리하며, RGB 수신 콜백은 depth/CameraInfo snapshot을 저장하고 즉시 반환한다. TTL 초과 결과 및 덮어쓴 프레임은 미검출로 발행하지 않는다. 송신 대역폭 개선은 별도 현장 측정과 PR 범위다.

<a id="packages"></a>
## 3. 패키지 및 노드 구조

![패키지 계층 및 의존성](docs/readme_assets/packages.svg)

### 3-1. 패키지별 책임

| 패키지 | 노드 / 주요 모듈 | 입출력 및 책임 |
|---|---|---|
| [mini_interfaces](mini_interfaces/README.md) | 7 Msg, 1 Srv, 1 예약 Action | 공통 IDL; 런타임 노드 없음 |
| [mini_common](mini_common/README.md) | contracts, geometry, static_grid, ros_metrics, experiment | config, 좌표, freshness, map 검사, 독립 recorder; 런타임 노드 없음 |
| [mini_vision](mini_vision/README.md) | mini_global_detector, mini_local_detector | USB / OAK-D → TargetObservation |
| [mini_tracking](mini_tracking/README.md) | MotionHistory, search_strategy; ROS 노드 없음 | map 위치 이력, CV/CTRV, 탐색점 순위 반환 |
| [mini_control](mini_control/README.md) | mini_controller, mini_velocity_arbiter, mini_experiment_recorder | FSM, 검색 실행, goal, 제어권, 로그; tracking API 호출 |
| [mini_navigation](mini_navigation/README.md) | mini_follow; 외부 SLAM/Nav2 연동 자리 | 관측+mode → follow cmd; 검증된 Nav2 action 및 nav cmd |
| [mini_bringup](mini_bringup/README.md) | 역할별 launch, system.yaml, search.yaml | 공통 설정과 실행 배치 |
| [mini_fake](mini_fake/README.md) | mini_fake_world | 합성 map, TF, 관측, Nav2 action과 속도 |
| [mini_gui](mini_gui/README.md) | mini_dashboard, mini_map_overlay | START/STOP, 상태, RViz MarkerArray |

mini_tracking은 mini_controller 프로세스에서 호출하는 순수 Python 모듈이다. 별도 ROS 노드나 토픽, 추가 Wi-Fi 트래픽 없이 독립적으로 개발·시험할 수 있다. 기존 launch와 제어권은 변하지 않는다. [Python API 및 개발 계약](mini_tracking/README.md).

### 3-2. 실행 노드 명세

| 노드명 | 패키지 / executable | 실행 명령 | 코드 주기 / 트리거 |
|---|---|---|---|
| mini_global_detector | mini_vision / global_detector | ./run.sh vision-global | 최대 10 Hz 추론 타이머 |
| mini_local_detector | mini_vision / local_detector | ./run.sh vision-local | RGB 콜백 → 최신 프레임 작업자, depth/CameraInfo 캐시 |
| mini_controller | mini_control / controller | ./run.sh control | 10 Hz |
| mini_follow | mini_navigation / follow_controller | ./run.sh follow | 10 Hz |
| mini_velocity_arbiter | mini_control / velocity_arbiter | ./run.sh robot | 20 Hz |
| mini_experiment_recorder | mini_control / experiment_recorder | control/fake 자동 기동 | topic callback, 5 s checkpoint |
| mini_fake_world | mini_fake / fake_world | ./run.sh fake | physics 20 Hz, observation 4 Hz, map 1 Hz |
| mini_dashboard | mini_gui / dashboard | ./run.sh gui | Tk event loop / ROS callback |
| mini_map_overlay | mini_gui / map_overlay | ./run.sh gui | 4 Hz |

Nav2, SLAM, AMCL 및 OAK-D는 외부 노드이며 실제 장비 설정으로 기동한다. local inference hook과 실물 Nav2 설정은 구현/검증 필요. Fake launch는 controller, follow, arbiter, recorder와 fake_world를 함께 기동하며 실제 hardware 출력이 아닌 Fake 출력만 사용한다.

### 3-3. 저장소 트리
```
mini_project/
├── mini_interfaces/     # 고정 Msg/Srv/Action 계약 + SearchState / RuntimeMetric
├── mini_common/         # shared geometry, static_grid, config, freshness
├── mini_tracking/       # CTRV, search_strategy (독립 Python 라이브러리)
├── mini_control/        # FSM, target/goal/search manager, Nav2 client, arbiter
├── mini_vision/         # global detector + calibration / local detector hook
├── mini_navigation/     # follow_math, follow_controller, 실물 검증용 Nav2 설정
├── mini_bringup/        # system.yaml / search.yaml / Fake config / roles
├── mini_fake/           # 합성 칸막이 점유지도와 카메라/Action/Fake TF
├── mini_gui/            # Tk 상태/조작 및 RViz marker
├── maps/lab/            # 실제 SLAM map 및 보정 입력 (아직 없음)
├── models/{global,local}/ # 팀 가중치 best.pt 저장 (git 제외)
├── experiments/        # 자동 실험 기록 및 분석
├── docs/               # 상세 계약, FSM, 테스트, 검증기록
├── scripts/            # 카메라 보정·실험 분석·테스트
├── tests/              # ROS 없이 실행 가능한 core, partition, contract test
└── run.sh
```

<a id="setup"></a>
## 4. 개발 환경 및 오프라인 검증
지원 개발 환경: Ubuntu 24.04 / ROS 2 Jazzy, Python 3, PyYAML, FastDDS 기반 실험 환경. 실제 카메라 모델 추론 환경은 [MODEL_RUNTIME.md](docs/MODEL_RUNTIME.md)를 따른다.

~~~bash
sudo apt install python3-yaml python3-colcon-common-extensions python3-pytest python3-tk \
  python3-opencv python3-numpy ros-jazzy-nav2-msgs ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
mkdir -p ~/mini_ws/src && cd ~/mini_ws/src
git clone https://github.com/CHOI-510/rokey10_b2_mini_project.git mini_project
cd mini_project
~~~

Python 3 + PyYAML 환경에서 ROS 런타임 없이 단위 테스트가 가능하다.
```bash
cd ~/mini_ws/src/mini_project
chmod +x run.sh
./run.sh test
```
ROS 2 Jazzy 설치된 PC에서 (네트워크/venv/ROS 환경 확인 후):
```bash
source /opt/ros/jazzy/setup.bash
./run.sh build
./run.sh fake scenario:=partition_hidden
```
두 번째 터미널:
```bash
cd mini_project
export ROS_DOMAIN_ID=179  # 기본 Fake 격리 domain
./run.sh start
# 각 terminal 탭에서 모니터링 가능
ros2 topic echo /mini/control/state
ros2 topic echo /mini/control/search
ros2 topic echo /mini/control/mode
./run.sh stop
```
위 ros2 직접 명령은 ROS/overlay source가 된 셸에서 사용한다.
Fake GUI:
```bash
export ROS_DOMAIN_ID=179
MINI_SEARCH="$PWD/mini_bringup/config/fake_partition_search.yaml" ./run.sh gui
```
Fake는 실제 로봇 도메인과 혼용 금지. 기존 FastDDS Discovery Server 변수/프로파일이
실물 연결용이면 별도 셸에서 Fake 전용 설정을 확인한다. Fake의 최종 속도는
/mini/fake/cmd_vel만 사용한다. 실제 하드웨어 출력은 기본 비활성화.

| Fake scenario | 조건 |
|---|---|
| partition_hidden (기본) | 왼쪽 로봇, 오른쪽 RC카, 양 시야 사각; Waypoint 스캔·재탐지 |
| partition_global | 벽 너머 RC카를 고정 웹캠이 본다고 가정; 벽 돌아 접근 |
| partition_loss | 합성 RC카가 좌→상단 통로→우측으로 이동; 시야 변화 및 유실/재탐색 확인 |
| global_only / local_only / handoff | 기존 열린 공간 센서별 접근·제어권 전환 |
| loss_reacquire / lost | 기존 열린 공간에서 강제 관측 유실/재검출 및 탐색 소진 |

Fake의 실제 ROS 실행은 Jazzy에서 검증해야 한다. Fake에서는 벽 점유지도에 대한
4-connected path를 간략화하여 움직이며, 실제 Nav2의 정확한 동작을 복제하지 않는다.

<a id="bringup"></a>
## 5. 실물 시스템 통합 절차
### 5-1. SLAM 및 Nav2
1. RC카를 맵 장애물로 고정하지 않도록 테스트 물체 위치에 주의하고 정적 외곽/내부 벽을 매핑.
2. 팀에서 성공한 SLAM 설정으로 maps/lab/map.yaml + map.pgm 저장.
3. 정적 map_server + AMCL + Nav2를 기동하고 map→base TF/도착/취소 검증.
4. 실측 로봇 footprint 및 통로 폭과 costmap inflation 검증. system.yaml planning.clearance_m
   (초기 0.20m, 실제 안전한 값 미확정)와 occupancy threshold 보정.
5. 실제 map topic과 QoS, Action 이름, cmd_vel type 확인 후 system.yaml 수정.
   주행 노드 최종 출력은 /mini/cmd_vel/nav2 로 remap하고 /robot6/cmd_vel로 직접 발행 금지.
6. RViz 실제 지도상 왼쪽 출발, 칸막이 끝, 반대편, 사각지대 관측점의 **도달 가능한**
   scan waypoint 좌표·yaw를 지정. 중간 경로는 Nav2가 계획. 각 Pose 실제 성공 확인.
   범용 stock launch는 실제 검증 설정이 없어 자동 연결하지 않는다.

### 5-2. 외부 웹캠
1. models/global/best.pt 배치, class rc_car / dummy 확인, 웹캠 고정 및 영상 확보.
2. 동일 물리 바닥 점을 픽셀과 SLAM map meter로 각각 기록. calibration_points.csv에
   non-collinear fit >=4 + independent check >=2 입력.
3. 실제 해상도/허용 오차로 실행 (아래 값은 예시):
```bash
python3 scripts/calibrate_webcam.py --points maps/lab/calibration_points.csv \
 --width 640 --height 480 --max-error 0.10 --output maps/lab/webcam_calibration.yaml
```
4. 보정에 통과한 Homography 유효 바닥 영역을 search.yaml webcam_coverage에 옮기고,
   **실제 영상으로** 칸막이 뒤 보이는 곳·가려진 곳을 확인해 webcam_occlusions 및
   waypoint별 webcam_visibility=blind/visible/unknown 지정. 높은 웹캠은 벽 너머를
   볼 수 있으므로 지도의 벽만으로 웹캠 가림 여부를 단정하지 않는다.
5. ./run.sh vision-global. ROS 메시지와 알려진 실측 지점 오차 검증.

### 5-3. 로컬 비전 및 추종 제어
1. models/local/best.pt와 OAK-D 실제 토픽/CameraInfo/QoS/encoding 확인.
2. mini_vision/mini_vision/local_detector.py의 infer_and_project hook 구현:
   RGB YOLO → 올바른 registered depth/동기화 → optical 좌표 → base TF → x,y m.
   RGB 640×480, depth 250×250 단순 resize로 맞추지 않는다. RGB와 depth 각 획득 stamp 기록.
3. 감지된 RC카 metric invalid는 검출 false가 아니라 detected=true + distance_valid=false.
   실제 처리했고 RC카 없음일 때만 detected=false. 입력 자체 없다면 발행하지 않음.
4. ./run.sh vision-local; 로컬 message 확인. 실제 이전 depth 0.62Hz/RGB 2Hz 관측은
   0.8s depth TTL에서 추종 끊김이 예상된다. 주기/정합 개선 또는 보수적 테스트 파라미터 튜닝.
5. 주행 모듈 follow_math.py 또는 follow_controller.py: stand-off, deadband, 방향, max speed,
   stale timeout 검증. /mini/cmd_vel/follow만 발행; 실제 하드웨어 직접 publish 금지.

### 5-4. 추적·예측·검색 전략
1. A의 두 관측 메시지를 기록하고 map 좌표/획득 timestamp 기반으로 동일 rc_car_1 이력 검증.
2. mini_tracking/mini_tracking/ctrv.py 기본 MotionHistory.add/estimate/predict 계약 유지. 1점 last, 2점 CV, 3점 이상 CTRV
   비교(필요시 필터 개선). camera source 전환 시 좌표 jump를 속도라고 판단하지 않는다.
3. mini_tracking/mini_tracking/search_strategy.py make_plan / coverage_rank를 개선. 실제 A/B 확인된 waypoint를 순서화한다.
   SearchManager의 generation/tag, arrived, dwell, FSM 전이 및 제어권 부분 수정 금지.
4. ./run.sh test; experiments에 위치 예측 오차 및 재탐색 시간 기록.
   학습 데이터는 모델 훈련/검출 성능 검증용이고 런타임 입력은 각 카메라의 best.pt와 실시간 영상이다.

### 5-5. 전체 시스템 기동 및 통합 검증
모든 PC 동일한 공통 YAML과 ROS domain, 실제 Discovery Server 설정 사용.
```bash
./run.sh control run_kind:=real scenario:=wall_global  # 평가 시 실물 실험 구분 및 final cmd 기록
./run.sh vision-global  # RTX 4070 (USB 웹캠 연결)
./run.sh vision-local   # RTX 3060 (OAK-D 영상 수신)
./run.sh follow         # RTX 3060 권장
./run.sh gui            # RTX 4070 권장
```
각 명령은 해당 호스트의 별도 셸에서 실행한다. 검증된 Nav2 실행 절차는 별도 적용한다. control의 기본 run_kind=unclassified에서는 최종 하드웨어 속도 토픽을 구독하지 않으므로 실물 평가 시 반드시 real을 명시한다.
```bash
ros2 topic info -v /robot6/map
ros2 topic info -v /robot6/cmd_vel
ros2 topic info -v /mini/cmd_vel/nav2
ros2 action list -t
```
실물 velocity gate는 로봇 쪽에서 독립 실행 가능한 환경 확인 후 기본 안전과 단일 publisher
검증 및 정지 조작자 확보 후에만 `./run.sh robot hardware_enabled:=true`로 명시 활성화.
기본 `./run.sh robot`은 Fake 출력이다. 통신 단절 시 실제 로봇 정지 여부는 별도 현장 검증 필요.

<a id="interfaces"></a>
## 6. ROS 2 인터페이스 명세

**원본:** [system.yaml](mini_bringup/config/system.yaml), [search.yaml](mini_bringup/config/search.yaml), [mini_interfaces](mini_interfaces/). [전체 필드·QoS·오류 처리 및 IDL 원문](docs/ROS_CONTRACT.md).

### 6-1. 토픽 연결 및 타입

프로젝트 일반 메시지 R10 = Reliable/Volatile/Keep Last 10. RuntimeMetric BE30 = Best Effort/Volatile/Keep Last 30. 센서 및 TF는 실제 publisher에 맞는 QoS 별도 확인. 외부 장비 토픽명과 frame은 기본 설정 가정이다.

| 토픽 | 메시지 타입 | 발행 → 주요 구독 | QoS / 주기 |
|---|---|---|---|
| /robot6/oakd/rgb/image_raw | sensor_msgs/Image | OAK-D → local_detector | Best Effort / Volatile / Keep Last 1 (구독) |
| /robot6/oakd/stereo/image_raw | sensor_msgs/Image | OAK-D → local_detector | Sensor |
| /robot6/oakd/rgb/camera_info | sensor_msgs/CameraInfo | OAK-D → local_detector | Sensor |
| /mini/vision/global/observation | TargetObservation | global_detector → controller, recorder | R10 / 최대 10 Hz 추론 타이머 |
| /mini/vision/local/observation | TargetObservation | local_detector → controller, follow, recorder | R10 / 최신 프레임 처리 완료 시 |
| /robot6/map | nav_msgs/OccupancyGrid | map_server → controller | Reliable/Transient Local 1 기본 |
| /tf, /tf_static | tf2_msgs/TFMessage | localization/robot → controller | tf2 |
| /mini/target/estimate | TargetEstimate | controller → GUI/overlay/recorder | R10 / 10 Hz |
| /mini/control/state | MissionState | controller → GUI/recorder | R10 / 10 Hz |
| /mini/control/mode | ControlState | controller → follow/arbiter/GUI/recorder | R10 / 10 Hz |
| /mini/control/health | HealthState | controller → GUI/recorder | R10 / 10 Hz |
| /mini/control/search | SearchState | controller → GUI/overlay/recorder | R10 / 10 Hz |
| /mini/telemetry/runtime | RuntimeMetric | vision/controller/Nav2 adapter/fake → recorder | BE30 / 이벤트 |
| /mini/cmd_vel/nav2 | geometry_msgs/TwistStamped 기본, Twist 선택 | Nav2 → arbiter/recorder | R10 / Nav2 주기 |
| /mini/cmd_vel/follow | geometry_msgs/TwistStamped | follow → arbiter/recorder | R10 / 10 Hz |
| /mini/fake/cmd_vel | geometry_msgs/TwistStamped | arbiter → fake world/fake recorder | R10 / 20 Hz |
| /robot6/cmd_vel | geometry_msgs/TwistStamped 기본, Twist 선택 | hardware arbiter → robot/real recorder | R10 / 20 Hz |
| /mini/gui/map_overlay | visualization_msgs/MarkerArray | overlay → RViz | R10 / 4 Hz |

커스텀 메시지 전부 mini_interfaces/msg/ 타입이다. Fake에서는 fake_world가 map, TF, 관측, Nav2 서버/속도 출력을 대신한다. Real/Fake 동시 publisher 금지.

### 6-2. TargetObservation (비전 → 관제/Follow)

~~~text
std_msgs/Header header
string source
string class_name
string target_id
bool detected
float32 confidence
bool position_valid
geometry_msgs/Point position
bool distance_valid
float32 distance_m
float32 bearing_rad
builtin_interfaces/Time depth_stamp
~~~

| 필드 | 고정 웹캠 (global) | 로봇 RGB-D (local) |
|---|---|---|
| header.stamp | USB 수신 시각 (획득 대용) | RGB 획득 stamp |
| header.frame_id | map | base_link |
| source | global | local |
| class_name, target_id | rc_car, rc_car_1 | rc_car, rc_car_1 |
| detected, confidence | 검출 여부, [0,1] | 검출 여부, [0,1] |
| position_valid / position | true + map x/y (m) 필요 | base x/y (m) 기록 가능 |
| distance_valid / distance_m / bearing_rad | 사용하지 않음 | true + 수평 거리(m), 좌측 양수(rad) |
| depth_stamp | 사용하지 않음 | 대응 depth 획득 stamp 필수 |

관제는 confidence >=0.60, 유효 timestamp, source/type/frame/ID 및 FSM tick에서 관측한 서로 다른 2개 usable positive timestamp를 요구한다. 처리되지 않은 카메라 프레임까지 검사하는 것은 아니다. local은 depth TTL 및 RGB-depth skew도 검증한다. global/ local은 독립 관측으로 관리하며 source가 바뀐 경우 좌표 이력의 갑작스러운 차이에 유의한다.

| 상황 | 발행 계약 |
|---|---|
| 정상 검출 + 좌표 계산 완료 | detected=true, 해당 metric flag=true |
| 검출했으나 depth/TF/Homography 불확실 | detected=true, metric flag=false |
| 정상 처리했지만 RC카 미검출 | detected=false, metric flag=false |
| 센서/추론 실패 또는 미구현 | 새 관측을 발행하지 않음 → TTL 만료 후 stale |

실제 local hook은 아직 None을 반환한다. 정상 미검출을 위조하면 관제가 잘못 탐색할 수 있으므로 금지한다.

### 6-3. 관제 상태 메시지

| 타입 | 주요 필드 (원본 IDL 링크) | 사용처 |
|---|---|---|
| [TargetEstimate](mini_interfaces/msg/TargetEstimate.msg) | valid, global_visible, local_visible, selected_source, position_valid/position, local_valid/distance_m/bearing_rad, velocity_valid/velocity, moving, last_seen | 관측 선택, 위치/속도 확인 |
| [MissionState](mini_interfaces/msg/MissionState.msg) | state, reason, tracking_enabled, target_id | FSM의 의도/상태 |
| [ControlState](mini_interfaces/msg/ControlState.msg) | mode, epoch, enabled, reason | 실제 주행 제어권 |
| [HealthState](mini_interfaces/msg/HealthState.msg) | global_fresh, local_fresh, localization_ok, nav_ready, fault, detail | 상태 진단 |
| [SearchState](mini_interfaces/msg/SearchState.msg) | map_ready, active, phase, waypoint_id, zone, scan_index, scan_total, prediction_valid/prediction, detail | waypoint, scan 진행 및 예측 위치 |
| [RuntimeMetric](mini_interfaces/msg/RuntimeMetric.msg) | source, event, status, detail, capture_stamp, duration_ms, capture_age_ms, rgb_depth_skew_ms, payload_bytes, width/height/encoding, pose_valid/x/y/yaw | 진단 전용, FSM 제어 입력 금지 |

헤더와 유효성 flag를 확인하지 않고 0으로 채워진 좌표를 실제 값으로 해석하지 않는다. TargetEstimate의 visible은 사용자 화면의 raw detection이 아니라 usable 판정, 위치는 map m, 속도 map m/s. SearchState scan_index는 0-based, prediction은 map 위치 힌트이다.

### 6-4. 서비스 및 액션

| 이름 | 타입 | 요청 / 응답 | 서버 |
|---|---|---|---|
| /mini/control/start | std_srvs/srv/Trigger | 빈 요청 / success,message | mini_controller |
| /mini/control/stop | std_srvs/srv/Trigger | 빈 요청 / success,message | mini_controller |
| /mini/control/set_tracking | mini_interfaces/srv/SetTrackingMode | enabled(bool) / success,message | mini_controller |
| /robot6/navigate_to_pose | nav2_msgs/action/NavigateToPose | map PoseStamped(x,y,yaw quaternion) / action status, cancel, result | Nav2 또는 Fake |
| TrackTarget.action | mini_interfaces/action/TrackTarget | target_id,timeout_sec / success,message; feedback state,distance_m | 예약 정의, 서버 미제공 |

Nav2 goal은 controller의 adapter만 소유한다. 한 번에 하나의 outstanding goal, 취소 요청 후 terminal 결과 확인 전 FOLLOW 금지. 5초 취소 타임아웃 등 오류 시 FAULT/HOLD. 스캔은 waypoint 위치 및 방향을 동일 Nav2 action으로 실행한다.

### 6-5. 제어 모드 및 Watchdog

| ControlState.mode | 의미 | 승인 속도 |
|---|---|---|
| 0 HOLD | 대기, 거리 유지, 스캔 dwell, 취소 대기, 실패/장애 | 0 |
| 1 NAV2 | 접근 및 waypoint 이동 | /mini/cmd_vel/nav2 |
| 2 FOLLOW | 검증된 로컬 관측 기반 추종 | /mini/cmd_vel/follow |

Gate는 enabled=false, stale mode, stale command, 미승인 stream 및 비유한 명령을 차단한다. mode/epoch 변경 시 과거 command cache 폐기. Stamped command는 switch 이후 stamp 검증. 목표 방향에 따라 angular.z(rad/s), forward linear.x(m/s) 사용. 실제 속도 최종 송신자는 arbiter 하나만 있어야 한다. 소프트웨어 watchdog는 하드웨어 안전 장치를 대체하지 않는다.

| 공통 파라미터 | 기본값 | 적용 |
|---|---|---|
| TTL: global / local RGB / depth | 1.5 / 1.0 / 0.8 s | stale 판정 |
| RGB-depth skew | 0.30 s | 대응 depth 검사 |
| confidence / stable_frames | 0.60 / 2 | 안정화 |
| desired_distance / deadband | 0.60 / 0.10 m | 거리 유지 |
| goal update interval / distance | 1.0 s / 0.25 m | 접근 목표 갱신 |
| pose TTL | 1.0 s | TF 검증 |
| command TTL / mode TTL | 0.4 / 0.6 s | Gate |
| switch HOLD | 0.5 s | HOLD 진입 기준; Nav2 terminal 결과도 확인 |
| linear / angular limit | 0.10 m/s / 0.45 rad/s | 최종 속도 제한 |
| search duration / dwell / negative frames | 180 s / 2 s / 2 | 재탐색 제한 및 확인 |
| prediction horizon / history age | 2 / 8 s | CV/CTRV 검색 힌트 |

기본값은 YAML과 동일하며 장비 및 맵 검증 전의 초기값이다.

### 6-6. 개발자 인터페이스 확인

추적 알고리즘의 함수 계약은 [mini_tracking README](mini_tracking/README.md) 참조. ROS IDL, 토픽, QoS, frame/단위는 패키지 분리 전과 동일하다.

~~~bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 interface show mini_interfaces/msg/TargetObservation
ros2 interface show mini_interfaces/msg/ControlState
ros2 interface show mini_interfaces/msg/RuntimeMetric
ros2 topic info -v /mini/vision/local/observation
ros2 topic echo /mini/control/mode
ros2 action list -t
ros2 service list
~~~

전체 필드별 단위·부호·유효성 규칙·예외 처리·IDL 원문은 [ROS_CONTRACT.md](docs/ROS_CONTRACT.md)를 기준으로 확인하고 개발한다.

<a id="validation"></a>
## 7. 테스트 및 합격 기준
`./run.sh test`는 ROS 없이 실행되는 독립 테스트. docs/VALIDATION.md의 최신 결과 확인.
실물 테스트 순서: 카메라별 정지 RC카 → 벽 너머 웹캠만 탐지 → 둘 다 안 보임 → 탐색 및 스캔 →
RC카 이동/정지·재이동 → 유실/재탐색 → 센서 끊김/STOP.
평가: 미션 10회 성공률, 발견/접근/재탐색 시간, 위치 오차, 거리 MAE, 제어권 전환 및 정지 지연.

| 시나리오 | 기대 동작 / 합격 기준 |
|---|---|
| global에서만 RC카 탐지 | 벽을 직접 통과하지 않는 stand-off 접근 |
| local에서만 탐지 | 유효 거리/방향 및 통로 기준 Follow/HOLD |
| 초기 사각지대 | fresh negative + map/TF → 검증 waypoint 순회, scan dwell |
| 이동 중 RC카 소실 | 기존 goal 취소 → 탐색 → 새 관측으로 재획득 |
| 통신 또는 센서 단절 | TTL 만료, 비승인 속도 차단, 정지 확인 |
| 복수 START/STOP | trial 분리, 이전 데이터 보존, 실제 성공 여부 수동 판정 |

상세 재현 절차: [TEST_PLAN.md](docs/TEST_PLAN.md).
모든 Fake/단위 결과와 실제 실험 결과 구분. Nav2 경로와 실제 정지 확인이 되기 전 실물 모션 금지.

## 8. 알려진 미완료/제한
- 실제 맵/보정/waypoint/가중치/카메라 프레임·토픽과 Nav2 파라미터는 미정.
- 로컬 추론 metric hook은 의도적으로 미구현이며 실제 검출 결과를 위조하지 않는다.
- StaticGrid 검사는 정적 지도 기반 보수적 사전 필터, 실제 Nav2 planner/costmap 및
  로봇 안전을 대신하지 않는다. 동적 객체 및 높이별 가림은 자동 모델링하지 않는다.
- CTRV는 관측 이력 기반 단기 후보 우선순위용, 목표점으로 직행하지 않는다.
- 독립 테스트 및 ROS/실물 검증 상태는 docs/VALIDATION.md에 명시한다.
- 개발 브랜치의 변경은 회귀 테스트와 인터페이스 리뷰를 거쳐 main에 통합한다.

<a id="experiments"></a>
## 9. 자동 실험 데이터 기록 및 성능 평가

출력은 실행별 고유 폴더에 보존한다. Fake, real, unit test의 데이터는 분리하며 운영자가 성공/실패를 명시한다.
검증 데이터를 실행별로 누적하도록 experiment_recorder가 control/fake launch에서 기본 자동 실행.
읽기 전용 Subscriber이며 raw image 구독하지 않는다. ./run.sh test도 독립 실행별 케이스 결과 및
소요 시간, runner log 자동 저장.
~~~bash
./run.sh test
./run.sh fake scenario:=partition_hidden   # 자동 기록 ON
# 별도 terminal export ROS_DOMAIN_ID=179
./run.sh start
./run.sh stop
# 반복 START/STOP → T001, T002 ... 동일 세션
./run.sh control run_kind:=real scenario:=wall_global   # 실물 준비 후
~~~
launch console RUN_RECORD=... 경로 확인. 상세 파일/변수/이용법:
[experiments/README.md](experiments/README.md), [docs/VISION_NETWORK.md](docs/VISION_NETWORK.md).
시험 종류 fake/real/unclassified 구분. 매 검증 후 실제 결과 파일 확인.
STOP 후 operator 판정, 그래프 및 종합표:
~~~bash
RUN="experiments/runs/실제_세션명"  # 실제 경로로 변경
./run.sh result "$RUN" T001 success --notes "팀 합의 기준 충족"
./run.sh plot "$RUN" --trial T001
./run.sh summarize experiments/runs --output experiments/summaries/trials.csv
# Optional: 별도 same domain으로 저대역폭 rosbag
./run.sh bag fake
~~~
각 GPU 호스트에서 ./run.sh profile --label vision --interface wlan0 --duration 120 실행
(인터페이스 이름은 실제 NIC로 변경).
profile/ROS launch logs는 각 실행 PC에 생성, 팀 공유 저장소로 모아야 함.
CSV 원본 수정 금지. measured/predicted/synthetic/physical 구분.

그래프 출력: runtime_fps.png (수신/관측 발행/폐기 이벤트, 큐 대기·처리 시간, timestamp age 및 RGB-depth skew), control_distance.png
(제어 모드·관측 거리·속도 명령), map_trajectory.png (로봇 및 목표 추정 궤적).


## 10. 개발 문서

| 문서 | 내용 |
|---|---|
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | FSM 전이와 정적 지도 탐색 조건 |
| [ROS_CONTRACT.md](docs/ROS_CONTRACT.md) | node/topic/service/action ledger, 모든 IDL, 필드/단위/QoS |
| [TEAM_TASKS.md](docs/TEAM_TASKS.md) | 모듈별 구현 범위 및 검증 기준 |
| [TEAM_CONTRACT.md](docs/TEAM_CONTRACT.md) | 담당 범위, 공통 설정 SSOT 키 맵, 인터페이스 변경 및 Git 작업 규칙 |
| [MODEL_RUNTIME.md](docs/MODEL_RUNTIME.md) | YOLO 모델 준비 및 런타임 |
| [VISION_NETWORK.md](docs/VISION_NETWORK.md) | 영상 FPS, Wi-Fi, GPU 계측 |
| [TEST_PLAN.md](docs/TEST_PLAN.md) · [VALIDATION.md](docs/VALIDATION.md) | 테스트 시나리오 및 검증 결과 |
| [실험 가이드](experiments/README.md) | CSV, JSON, 그래프, 실행별 데이터 분석 |
| [AGENTS.md](AGENTS.md) | 구현 범위, 검증 증적 및 문서 규칙 |

도식은 저장소의 [Graphviz 원본](docs/readme_assets/)에서 재생성할 수 있다: dot -Tsvg input.dot -o output.svg.
