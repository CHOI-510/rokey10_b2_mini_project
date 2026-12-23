# mini_project — RC카 발견 · 접근 · 사각지대 탐색 · 연속 추종 (v3)
ROKEY 10기 B-2 Mini Project | TurtleBot4 robot6 | ROS 2 Jazzy / FastDDS

## 0. 목표와 실제 환경
외곽 및 내부 판지 칸막이가 있는 실험 공간에서 왼쪽 TurtleBot4가 벽 반대편 RC카를 찾아
목표 거리까지 접근하고, RC카가 움직이면 다시 따라가는 프로젝트다. 외부 고정 웹캠과
로봇 OAK-D 모델은 각각 학습/검출한다. RC카만 추적하며 dummy는 오검출 방지 클래스다.
별도 동적 장애물 회피 및 RMF는 범위 외지만 **실제 칸막이는 SLAM 정적 점유 지도에 포함**하고
Nav2의 기본 costmap 및 로봇 기본 안전 기능은 유지한다.
사진의 실제 크기, 웹캠 시야, SLAM 좌표, RC카 속도는 미확정이다. Fake 지도는 합성 테스트용이다.

## 1. 팀원 역할 — 팀장 + 팀원 3명 (팀장 목~일 부재)
| 역할 | 주 작업 파일 | 결과물/연결 |
|---|---|---|
| 팀장 최은정 (통합관제 판) | mini_interfaces, mini_common, mini_control/controller_node.py, mission_fsm.py, goal_manager.py, adapters, velocity_arbiter, mini_bringup, mini_fake, mini_gui | 공통 계약·FSM·제어권·Fake·통합 테스트를 먼저 고정 |
| 팀원 A 양쪽 비전·좌표 변환 | mini_vision/global_detector.py, local_detector.py, homography.py, maps/lab 보정 파일 | 웹캠 YOLO + Homography → map 관측 / OAK-D YOLO + Depth/TF → base 관측 |
| 팀원 B 주행·추종 (Nav2 희망자) | mini_navigation/launch, config, follow_math.py, follow_controller.py, 실제 map | SLAM·AMCL·Nav2 action·속도 remap, 접근·탐색 pose 실행·거리/각도 추종 |
| 팀원 C 추적·예측·탐색 알고리즘 | mini_control/ctrv.py, search_manager.py의 make_plan/coverage_rank + 담당 실험 | 관측 이력→CV/CTRV, 예측 검증, 탐색 waypoint 순위와 스캔 heading 제안 |

4개 과정: A가 발견 및 좌표화, B가 좌표 접근/scan 주행/연속 추종, C가 RC카의 상태 추적과
유실 예측·탐색 전략, 팀장은 FSM으로 연결한다. 팀장 부재 동안 팀원들이 공통 FSM/인터페이스/
제어권을 변경하지 않고 담당 파일만 교체한다. C는 제어권을 소유하지 않는다. CTRV는 위치
가설과 탐색 우선순위를 제공하고 실제 움직임은 B의 Nav2/Follow, 승인된 제어 모드는 FSM 소유.
A가 양쪽 모델을 연결할 때 C는 학습 모델 추론 결과·클래스 확인, timestamp/검출 연속성 테스트를
지원할 수 있지만 동일 파일을 동시 수정하지 않는다.
상세 계약: docs/TEAM_CONTRACT.md, docs/TEAM_TASKS.md, 각 패키지 README.

## 2. 동작 흐름
```mermaid
flowchart TD
  W[외부 웹캠 YOLO] --> H[Homography / map]
  O[OAK-D YOLO] --> D[동기화 Depth / base]
  H --> C[Target Manager / Mission FSM]
  D --> C
  S[SLAM 정적 map + TF] --> C
  C --> P[공통 지도 접근점 계산]
  C --> Q[CTRV / Waypoint 탐색 및 스캔]
  C --> F[Local Follow 제어]
  P --> N[Nav2 NavigateToPose]
  Q --> N
  N --> V[Velocity Arbiter / Watchdog]
  F --> V
  C --> V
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

## 3. 저장소 구조
```
mini_project/
├── mini_interfaces/     # 고정 Msg/Srv/Action 계약 + v2 SearchState (추가)
├── mini_common/         # shared geometry, static_grid, config, freshness
├── mini_control/        # FSM, target/goal/search manager, CTRV, Nav2 client, arbiter
├── mini_vision/         # global detector + calibration / local detector hook
├── mini_navigation/     # follow_math, follow_controller, 팀 검증 Nav2 설정 자리
├── mini_bringup/        # system.yaml / search.yaml / Fake config / roles
├── mini_fake/           # 합성 칸막이 점유지도와 카메라/Action/Fake TF
├── mini_gui/            # Tk 상태/조작 및 RViz marker
├── maps/lab/            # 실제 SLAM map 및 보정 입력 (아직 없음)
├── models/{global,local}/ # 팀 가중치 best.pt 저장 (git 제외)
├── experiments/        # 실험 결과 양식
├── docs/               # 상세 계약, FSM, 테스트, 검증기록
├── scripts/            # webcam calibration
├── tests/              # ROS 없이 실행 가능한 core, partition, contract test
└── run.sh
```

## 4. 오늘 바로 실행 (로봇 없이)
Python 3 + PyYAML 필요. ROS 런타임 없이 단위 테스트 가능.
```bash
cd mini_project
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

## 5. 내일의 실물 붙이기 순서
### 5-1. 팀원 B: SLAM 및 Nav2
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

### 5-2. 팀원 A: 외부 웹캠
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

### 5-3. 팀원 A: 로컬 비전 / 팀원 B: 추종
1. models/local/best.pt와 OAK-D 실제 토픽/CameraInfo/QoS/encoding 확인.
2. mini_vision/mini_vision/local_detector.py의 infer_and_project hook 구현:
   RGB YOLO → 올바른 registered depth/동기화 → optical 좌표 → base TF → x,y m.
   RGB 640×480, depth 250×250 단순 resize로 맞추지 않는다. RGB와 depth 각 획득 stamp 기록.
3. 감지된 RC카 metric invalid는 검출 false가 아니라 detected=true + distance_valid=false.
   실제 처리했고 RC카 없음일 때만 detected=false. 입력 자체 없다면 발행하지 않음.
4. ./run.sh vision-local; 로컬 message 확인. 실제 이전 depth 0.62Hz/RGB 2Hz 관측은
   0.8s depth TTL에서 추종 끊김이 예상된다. 주기/정합 개선 또는 보수적 테스트 파라미터 튜닝.
5. 팀원 B follow_math.py 또는 follow_controller.py 담당: stand-off, deadband, 방향, max speed,
   stale timeout 검증. /mini/cmd_vel/follow만 발행; 실제 하드웨어 직접 publish 금지.

### 5-4. 팀원 C: 추적·예측·검색 전략
1. A의 두 관측 메시지를 기록하고 map 좌표/획득 timestamp 기반으로 동일 rc_car_1 이력 검증.
2. ctrv.py 기본 MotionHistory.add/estimate/predict 계약 유지. 1점 last, 2점 CV, 3점 이상 CTRV
   비교(필요시 필터 개선). camera source 전환 시 좌표 jump를 속도라고 판단하지 않는다.
3. search_manager.py make_plan / coverage_rank만 개선. 실제 A/B 확인된 waypoint를 순서화한다.
   SearchManager의 generation/tag, arrived, dwell, FSM 전이 및 제어권 부분 수정 금지.
4. ./run.sh test; experiments에 위치 예측 오차 및 재탐색 시간 기록.
   학습 데이터는 모델 훈련/검출 성능 검증용이고 런타임 입력은 각 카메라의 best.pt와 실시간 영상이다.

### 5-5. 팀장 통합 판 (부재 시 팀원 공동 순서)
모든 PC 동일한 공통 YAML과 ROS domain, 실제 Discovery Server 설정 사용.
```bash
./run.sh control
./run.sh vision-global  # 웹캠 연결 PC
./run.sh vision-local   # OAK-D 추론 PC
./run.sh follow
./run.sh gui
```
각 명령은 담당 PC의 별도 셸. 팀원 B가 검증한 Nav2 실행은 별도.
```bash
ros2 topic info -v /robot6/map
ros2 topic info -v /robot6/cmd_vel
ros2 topic info -v /mini/cmd_vel/nav2
ros2 action list -t
```
실물 velocity gate는 로봇 쪽에서 독립 실행 가능한 환경 확인 후 기본 안전과 단일 publisher
검증 및 정지 조작자 확보 후에만 `./run.sh robot hardware_enabled:=true`로 명시 활성화.
기본 `./run.sh robot`은 Fake 출력이다. 통신 단절 시 실제 로봇 정지 여부는 별도 현장 검증 필요.

## 6. 공통 계약 핵심
관측 및 상태 타입은 mini_interfaces. 기존 메시지 필드·토픽·단위 변경 없음.
v2는 SearchState 및 정적 OccupancyGrid 입력만 추가했다. 인터페이스 변경 후 팀 PC 모두 rebuild.
- /mini/vision/global/observation, /mini/vision/local/observation: TargetObservation.
- /mini/control/state: MissionState; /mini/control/mode: ControlState.
- /mini/control/search: SearchState, scan index/waypoint/zone/prediction/map_ready.
- /robot6/map (실제 확인): nav_msgs/msg/OccupancyGrid.
- /robot6/navigate_to_pose (실제 확인): NavigateToPose Action.
- /mini/cmd_vel/{nav2,follow}: gate 입력. 오직 arbiter가 실제 robot cmd_vel 발행.
- /mini/control/start, stop: Trigger; 기존 SetTrackingMode 유지; TrackTarget.action은 예약 파일.
- 모든 timestamp 획득시각 기준, global map meter, local base meter/radian (좌측 양수).
- 진짜 미검출과 데이터 stale, invalid를 구별한다. 전체 ROS 계약 docs/ROS_CONTRACT.md.

## 7. 테스트 및 합격 기준
`./run.sh test`는 ROS 없이 실행되는 독립 테스트. docs/VALIDATION.md의 최신 결과 확인.
실물 테스트 순서: 카메라별 정지 RC카 → 벽 너머 웹캠만 탐지 → 둘 다 안 보임 → 탐색 및 스캔 →
RC카 이동/정지·재이동 → 유실/재탐색 → 센서 끊김/STOP.
평가: 미션 10회 성공률, 발견/접근/재탐색 시간, 위치 오차, 거리 MAE, 제어권 전환 및 정지 지연.
모든 Fake/단위 결과와 실제 실험 결과 구분. Nav2 경로와 실제 정지 확인이 되기 전 실물 모션 금지.

## 8. 알려진 미완료/제한
- 실제 맵/보정/waypoint/가중치/카메라 프레임·토픽과 Nav2 파라미터는 미정.
- 로컬 추론 metric hook은 의도적으로 미구현이며 실제 검출 결과를 위조하지 않는다.
- StaticGrid 검사는 정적 지도 기반 보수적 사전 필터, 실제 Nav2 planner/costmap 및
  로봇 안전을 대신하지 않는다. 동적 객체 및 높이별 가림은 자동 모델링하지 않는다.
- CTRV는 관측 이력 기반 단기 후보 우선순위용, 목표점으로 직행하지 않는다.
- Python 독립 테스트는 실행했고, ROS 2 Jazzy/colcon/실물은 이 작성 환경에 없어 미검증.
- GitHub push/merge 수행하지 않았다. 팀 repo에 공통 파일을 먼저 추가 후 담당 브랜치 생성.

## 9. V3 자동 실험 데이터 기록 (팀장 부재 중 필수)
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
RUN=experiments/runs/<실제_세션명>
./run.sh result "$RUN" T001 success --notes "팀 합의 기준 충족"
./run.sh plot "$RUN" --trial T001
./run.sh summarize experiments/runs --output experiments/summaries/trials.csv
# Optional: 별도 same domain으로 저대역폭 rosbag
./run.sh bag fake
~~~
두 GPU PC 각각: ./run.sh profile --label <역할> --interface <실제 NIC> --duration 120
profile/ROS launch logs는 각 실행 PC에 생성, 팀 공유 저장소로 모아야 함.
CSV 원본 수정 금지. measured/predicted/synthetic/physical 구분.
