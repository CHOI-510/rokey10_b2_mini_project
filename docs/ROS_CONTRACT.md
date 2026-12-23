# ROS 2 인터페이스 명세

**규범 원본:** [system.yaml](../mini_bringup/config/system.yaml) · [search.yaml](../mini_bringup/config/search.yaml) · [메시지](../mini_interfaces/msg) · [서비스](../mini_interfaces/srv) · [액션](../mini_interfaces/action).

![인터페이스 구조](readme_assets/interfaces.svg)

이 문서의 이름과 기본값은 저장소 구현을 기준으로 한다. 로봇 드라이버 및 Nav2의 실제 토픽, TF 이름, QoS와 메시지 타입은 실물에서 확인해야 한다. 공통 YAML의 변경은 모든 호스트에 동일하게 배포한다.

## 1. 노드 및 토픽 계약

표에서 R10 = RELIABLE / VOLATILE / KEEP_LAST 10, BE30 = BEST_EFFORT / VOLATILE / KEEP_LAST 30, Sensor = ROS sensor data QoS(실제 publisher와 호환성 확인), TL1 = RELIABLE / TRANSIENT_LOCAL / KEEP_LAST 1. `mini_interfaces/msg/`는 표에서 생략한다. 아래 주기는 타이머 설정이며 실제 처리/송신 속도 보장이 아니다.

| 설정 키 / 토픽 | 메시지 타입 | 발행 → 구독 | QoS / 주기 |
|---|---|---|---|
| vision.rgb_topic: `/robot6/oakd/rgb/image_raw` | sensor_msgs/msg/Image | OAK-D → mini_local_detector | BEST_EFFORT / VOLATILE / KEEP_LAST 1 (RGB 구독) / 센서 주기 |
| vision.depth_topic: `/robot6/oakd/stereo/image_raw` | sensor_msgs/msg/Image | OAK-D → mini_local_detector | Sensor / 센서 주기 |
| vision.camera_info_topic: `/robot6/oakd/rgb/camera_info` | sensor_msgs/msg/CameraInfo | OAK-D → mini_local_detector | Sensor / 센서 주기 |
| global_observation: `/mini/vision/global/observation` | TargetObservation | mini_global_detector (Fake: mini_fake_world) → mini_controller, recorder | R10 / 최대 타이머 10 Hz, 실제 처리 프레임 |
| local_observation: `/mini/vision/local/observation` | TargetObservation | mini_local_detector (Fake: mini_fake_world) → mini_controller, mini_follow, recorder | R10 / 실제 RGB 처리 프레임 |
| map: `/robot6/map` | nav_msgs/msg/OccupancyGrid | map_server (Fake: mini_fake_world) → mini_controller | TL1 기본 / 지도 변경 시; Fake 1 Hz |
| `/tf`, `/tf_static` | tf2_msgs/msg/TFMessage | localization / robot TF → controller; Fake TF | tf2 기본 QoS |
| estimate: `/mini/target/estimate` | TargetEstimate | mini_controller → dashboard, map_overlay, recorder | R10 / 10 Hz |
| mission: `/mini/control/state` | MissionState | mini_controller → dashboard, recorder | R10 / 10 Hz |
| mode: `/mini/control/mode` | ControlState | mini_controller → mini_follow, mini_velocity_arbiter, dashboard, recorder; Fake world | R10 / 10 Hz 및 STOP 시 |
| health: `/mini/control/health` | HealthState | mini_controller → dashboard, recorder | R10 / 10 Hz |
| search_state: `/mini/control/search` | SearchState | mini_controller → dashboard, map_overlay, recorder | R10 / 10 Hz |
| runtime_metric: `/mini/telemetry/runtime` | RuntimeMetric | detector, controller, Nav2 adapter(동일 controller 노드), Fake world → recorder | BE30 / 이벤트 발생 시 |
| nav_cmd: `/mini/cmd_vel/nav2` | geometry_msgs/msg/TwistStamped 기본; Twist 설정 가능 | Nav2 최종 출력 (Fake world) → arbiter, recorder | R10 / Nav2 설정 |
| follow_cmd: `/mini/cmd_vel/follow` | geometry_msgs/msg/TwistStamped | mini_follow → arbiter, recorder | R10 / 10 Hz |
| fake_cmd: `/mini/fake/cmd_vel` | geometry_msgs/msg/TwistStamped | arbiter → mini_fake_world, fake recorder | R10 / 20 Hz |
| hardware_cmd: `/robot6/cmd_vel` | TwistStamped 기본; Twist 설정 가능 | arbiter(명시 실물 활성화) → 로봇, real recorder | R10 / 20 Hz |
| `/mini/gui/map_overlay` | visualization_msgs/msg/MarkerArray | mini_map_overlay → RViz | R10 / 4 Hz |

관제, 추종, Gate는 해당 노드마다 config_file 파라미터로 같은 system.yaml을 사용한다. 실제 로봇 센서/TF 및 Nav2 action 토픽 명칭은 기본 설정 가정이며, 런타임을 보장하지 않는다. Fake 도메인은 179이며 실제 로봇과 혼용하지 않는다. Fake world의 observation 주기는 4 Hz, physics는 20 Hz다.

## 2. Service / Action

| 이름 | 타입 | 호출자 → 서버 | 요청 / 결과 |
|---|---|---|---|
| `/mini/control/start` | std_srvs/srv/Trigger | CLI/dashboard → controller | 빈 요청 → success, message; 기존 미션 활성화(FAULT 래치 시 거부) |
| `/mini/control/stop` | std_srvs/srv/Trigger | CLI/dashboard → controller | 빈 요청 → success, message; FSM/이력 리셋, Nav2 취소 요청 및 HOLD |
| `/mini/control/set_tracking` | mini_interfaces/srv/SetTrackingMode | CLI → controller | enabled(bool) → success(bool), message(string); true=start, false=stop |
| `/robot6/navigate_to_pose` | nav2_msgs/action/NavigateToPose | controller의 Nav2Client → Nav2 또는 Fake world | Goal.pose = PoseStamped(map), x,y metre + yaw quaternion; 수락/거부, cancel 응답, terminal result |
| TrackTarget.action | mini_interfaces/action/TrackTarget | **예약 정의, 서버 없음** | target_id, timeout_sec → success,message; feedback state,distance_m |

`start`의 success는 명령 수락이지 전체 미션 성공이 아니다. `stop` 응답 역시 물리 정지 확인이 아니다. Nav2 action cancellation ACK만으로 FOLLOW를 승인하지 않는다. 마지막 goal이 terminal result로 끝나거나 수락 전 거부되고 HOLD 전환 조건을 충족한 다음 제어 모드를 재평가한다. 0.5초 HOLD 시간은 HOLD 진입 시각부터 측정되며 terminal 시점부터 별도로 재시작하는 것이 아니다. Cancel 요청 후 5초 초과 또는 adapter 오류는 FAULT로 래치하고 HOLD를 유지한다.

~~~bash
ros2 service type /mini/control/start
ros2 service call /mini/control/set_tracking mini_interfaces/srv/SetTrackingMode "{enabled: true}"
ros2 service call /mini/control/stop std_srvs/srv/Trigger '{}'
ros2 action info /robot6/navigate_to_pose
~~~

위 조작은 격리된 Fake 또는 검증된 실물 실행에서만 사용한다. 실행 중 별도 CLI로 Nav2 goal을 직접 발행하지 않는다.

## 3. 메시지 필드와 유효성

### TargetObservation — 비전/좌표 변환 모듈 필수 출력

| 필드 | 타입 | 계약 |
|---|---|---|
| header.stamp | builtin_interfaces/Time | 영상 획득 시각; USB는 host receipt 대용. 추론 완료 시각으로 덮어쓰지 않는다 |
| header.frame_id | string | global은 map, local은 base_link (설정 참조) |
| source | string | 정확히 global 또는 local, 토픽에 대응. 다른 source 수신은 무시 |
| class_name / target_id | string / string | rc_car / rc_car_1; dummy는 미추종 |
| detected | bool | 실제 프레임 처리 결과 RC카 존재 여부. 입력 실패/미구현은 negative 발행 금지 |
| confidence | float32 | 검출 신뢰도 [0,1], 기본 사용 기준 >=0.60 |
| position_valid | bool | position 필드 유효 여부; global metric 사용 필수 |
| position | geometry_msgs/Point | global map x/y(m); local hook의 base x/y(m), z는 사용하지 않음 |
| distance_valid | bool | local distance_m/bearing_rad 및 대응 depth_stamp의 유효성 |
| distance_m | float32 | local 수평 거리 >0 (m), hypot(x,y) |
| bearing_rad | float32 | local atan2(y,x), [-pi,pi], 좌측 양수 |
| depth_stamp | builtin_interfaces/Time | 정합된 depth 획득 시각, local metric 필수. global에서는 사용 안 함 |

global 사용 조건: 유효한 map 좌표 및 유한 x/y, detected, 신뢰도, 시간/클래스/ID/프레임 계약. local 사용 조건: 유효 거리·방향, depth timestamp와 skew, 신뢰도, 시간/클래스/ID/프레임 계약. 유효한 local 관측이어도 map-frame 변환에 필요한 camera-time TF가 없으면 관제는 이동을 허용하지 않는다.

| 관측 종류 | detected | metric flag | 처리 |
|---|---|---|---|
| 유효 positive | true | global position_valid=true / local distance_valid=true | 다른 검증 조건 통과 시 관제 사용 |
| 좌표 불확실 positive | true | false | 단순 미탐지 아님; VERIFY_TARGET 또는 독립 source 사용 |
| 정상 negative | false | false | 정상 처리한 프레임에서 RC카 없음; 검색 후보 |
| 데이터 미수신/오류 | 발행하지 않음 | 해당 없음 | 기존 데이터 TTL 만료 후 STALE |
| source/id/frame 불일치 | 무관 | 무관 | INVALID; 탐색 근거 금지 |

동일 시각을 반복 발행해도 관제 안정 프레임 카운트는 증가하지 않는다. header.stamp와 수신 시각 모두 TTL 판정에 사용되며, 최대 0.1초 미래 stamp 허용. 호스트 시계 동기화 필수.

**좌표 변환 경계:** global 모델의 bbox bottom-center를 Homography에 투영할 때 보정 해상도 및 유효 ROI를 확인한다. local의 RGB-Depth 정합은 단순 resize가 아니라 실제 intrinsics/registration/TF 검증이 필요하다. `infer_and_project(rgb, depth, info)`는 처리 불가 시 None, 정상 미검출이면 {"detected": false}, 유효 검출이면 {"detected": true, "confidence": c, "x": base_x, "y": base_y, "depth_stamp": depth.header.stamp} 반환. 검출은 했으나 좌표 불명확하면 x/y/depth_stamp 없는 positive 반환. 현재 hook은 미구현이며 None을 반환한다.

### 관제 출력 (모두 10 Hz 설정)

| 메시지 | 필드 | 의미 / 소비자 |
|---|---|---|
| TargetEstimate | header, target_id | map frame, 관제 tick 시각 |
|  | valid, selected_source, global_visible, local_visible | 선택된 유효 관측 여부, 선택 source(global/local/빈 문자열), 각 source의 usable 판정(단순 YOLO 검출 아님) |
|  | position_valid, position | 유효 map x/y(m). valid=true라도 map 좌표 없을 수 있음 |
|  | local_valid, distance_m, bearing_rad | 사용 가능한 로컬 수평 거리·방향 |
|  | velocity_valid, velocity, moving, last_seen | history 기반 map vx/vy(m/s), 유효 속도에서 0.03m/s 초과 moving, 선택된 관측의 획득 시각(미선택 시 기본값) |
| MissionState | header, state, reason, tracking_enabled, target_id | FSM 의도 및 진단; 실제 허용 속도는 ControlState 참조 |
| ControlState | header, mode, epoch, enabled, reason | 제어권 HOLD=0 / NAV2=1 / FOLLOW=2, 모드 변경 카운터, 실행 활성 여부. disabled는 HOLD |
| HealthState | header, global_fresh, local_fresh, localization_ok, nav_ready, fault, detail | 센서 freshness, 최신 TF, action server readiness, fault 래치, 설명 |
| SearchState | header, map_ready, active, phase, waypoint_id, zone, scan_index, scan_total, prediction_valid, prediction, detail | map 준비 여부, 탐색 진행, phase=FSM 상태, 현재 waypoint/zone, 0-based index/전체 scan pose 수, map 예측 위치(m), 설명 |

SearchState prediction은 탐색 순위를 위한 가설이며 Nav2 목표점이 아니다. OccupancyGrid.header.frame_id=map; resolution m/cell, origin pose 및 row-major data 사용. Unknown -1, occupied >=50 및 지도 밖은 blocked. 정적 map 변경 시 goal 취소와 검색 plan 무효화.

### RuntimeMetric — 진단 전용, 제어 입력 금지

| 필드 | 의미 |
|---|---|
| header | 발행 시각; pose frame은 설정 map 기준(별도 frame 값 보장 없음) |
| source, event, status, detail | 이벤트 식별 및 진단 설명 |
| capture_stamp | 획득/USB 수신 시각, 미측정 시 0 |
| duration_ms | 로컬 monotonic elapsed; GPU kernel-only 시간이 아님 |
| capture_age_ms, rgb_depth_skew_ms | 시계 차이 기반 age 및 signed RGB-depth skew; 없으면 NaN |
| payload_bytes, width, height, encoding | 해당 영상 payload/해상도/인코딩, 미해당 기본값 |
| pose_valid, x, y, yaw | 유효한 로봇 pose 또는 Nav2 goal, map m/rad |

주요 이벤트: global_rgb/local_rgb/local_depth frame_receive, global_rgb model_inference, frame_process; controller tick; Nav2 goal_request/goal_accepted/goal_cancel_requested/goal_cancel_reply/goal_terminal; Fake synthetic_target_truth. local model_inference는 hook 구현 후 실제 추론 시간을 계측한다. 최신 프레임 처리 추가 이벤트: frame_queue_wait(ok, monotonic ms), frame_drop(overwritten/stale_before/stale_after, 덮어쓰기 detail에 누적 횟수), rgb_depth_pair(within_bounds/outside_bounds/missing_depth, signed skew). 새 메시지 필드 없음. 진단 topic best-effort 유실은 가능한 조건이며 원본 영상을 추가 구독하지 않는다.

## 4. 제어권 계약 (Nav2 / Follow / Gate)

- MissionFSM이 desired mode를 결정한다. controller는 Nav2 goal의 수락·취소·terminal 확인과 HOLD 전환을 고려해 실제 ControlState를 발행한다. FSM.state와 실제 허용 mode는 순간적으로 다를 수 있다.
- Nav2와 Follow는 개별 velocity 토픽으로만 출력. Scan은 동일 NavigateToPose 액션(waypoint 위치·yaw)을 사용한다. 독립 scan velocity publisher 없음.
- TwistStamped.header.stamp는 현재 명령 생성 시각, frame_id=base_link. linear.x(m/s), angular.z(rad/s)만 사용. Stamped 명령은 freshness 및 switch stamp 이후인지 검사한다. Twist(비 stamped) 호환 모드는 수신 시각만 검증 가능하므로 stamped 우선.
- 현재 Follow는 distance <= desired_distance + distance_deadband (기본 0.70m)이면 선속도와 각속도 모두 0이며, 대상이 너무 가까워도 후진하지 않는다. FSM의 map_approach 역시 안전한 현재 위치 및 LOS 조건에서 map 거리 <= 해당 상한이면 HOLD한다.
- Gate는 mode/epoch 변경 시 이전 명령 캐시 삭제, 승인되지 않은 stream 폐기, stale mode/command 및 비유한 값 0 출력. 기본 clamp: 선속도 [0,0.10] m/s, 각속도 [-0.45,0.45] rad/s.
- 오직 velocity arbiter만 최종 속도 송신. 실제 하드웨어와 fake 출력은 택일; hardware_enabled 기본 false. 별도 로봇 드라이버 watchdog 및 물리 정지 검증 필요.

| system.yaml 키 (tracking 기준) | 현재 기본값 | 의미 |
|---|---:|---|
| global.timeout_sec | 1.5 s | global 관측 TTL |
| local.timeout_sec / local.depth_timeout_sec | 1.0 / 0.8 s | local RGB/depth TTL |
| local.max_rgb_depth_skew_sec | 0.30 s | 동기 허용 차이 |
| global.confidence_min / local.confidence_min | 0.60 / 0.60 | metric 사용 하한 |
| stable_frames | 2 | distinct positive stamp |
| desired_distance_m / distance_deadband_m | 0.60 / 0.10 m | 추종 목표 및 deadband |
| goal_update_interval_sec / goal_update_distance_m | 1.0 s / 0.25 m | 접근 goal 갱신 기준 |
| pose_timeout_sec | 1.0 s | map→base TF 시간 검증 |
| command_timeout_sec / mode_timeout_sec | 0.4 / 0.6 s | 속도 및 모드 watchdog |
| switch_hold_sec | 0.5 s | 전환 HOLD |
| max_linear_velocity / max_angular_velocity | 0.10 m/s / 0.45 rad/s | 출력 상한 |
| kp_linear / kp_angular / forward_bearing_limit_rad | 0.5 / 1.0 / 0.35 rad | local follower 초기 값 |

search.yaml 기본: max_duration_sec=180, scan_min_frames=2, scan_dwell_sec=2, prediction_horizon_sec=2, history_max_age_sec=8, max_target_speed_mps=1.0. 실제 waypoint는 미입력 상태. 현장 SLAM 및 카메라 FOV 검증 후 채운다. 모든 값은 초기 설정이며 실제 장비에서 보정 후 확정한다.

## 5. 확인 명령 (빌드 후 ROS overlay source 필요)

~~~bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 interface show mini_interfaces/msg/TargetObservation
ros2 interface show mini_interfaces/msg/ControlState
ros2 interface show mini_interfaces/msg/SearchState
ros2 interface show mini_interfaces/msg/RuntimeMetric
ros2 node list
ros2 topic info -v /mini/vision/local/observation
ros2 topic hz /mini/vision/local/observation
ros2 topic info -v /robot6/oakd/stereo/image_raw
ros2 topic info -v /robot6/cmd_vel
ros2 topic echo /mini/control/state
ros2 topic echo /mini/control/mode
ros2 topic echo /mini/control/search
ros2 action list -t
~~~

RGB-D FPS/대역폭은 단일 처리 노드의 metric 또는 필요한 짧은 별도 측정으로 확인한다. raw image의 반복 subscriber와 전체 bag record는 운영 중 피한다. [실험 기록 및 그래프](../experiments/README.md) · [네트워크 성능](VISION_NETWORK.md) · [모듈별 합격 기준](TEAM_TASKS.md).

## 6. 원본 IDL 정의

아래는 저장소 원본 정의를 그대로 읽어 작성한 명세이다. 실제 빌드 계약은 mini_interfaces 소스가 우선한다.

<details>
<summary>ControlState.msg — msg</summary>

~~~msg
std_msgs/Header header
uint8 HOLD=0
uint8 NAV2=1
uint8 FOLLOW=2
uint8 mode
uint64 epoch
bool enabled
string reason
~~~

</details>

<details>
<summary>HealthState.msg — msg</summary>

~~~msg
std_msgs/Header header
bool global_fresh
bool local_fresh
bool localization_ok
bool nav_ready
bool fault
string detail
~~~

</details>

<details>
<summary>MissionState.msg — msg</summary>

~~~msg
std_msgs/Header header
string state
string reason
bool tracking_enabled
string target_id
~~~

</details>

<details>
<summary>RuntimeMetric.msg — msg</summary>

~~~msg
# Low-bandwidth telemetry (BEST_EFFORT); never used for motion decisions.
std_msgs/Header header
string source
string event
string status
string detail
# Acquisition timestamp if available; 0 means unavailable.
builtin_interfaces/Time capture_stamp
# NaN means unmeasured. Duration is local monotonic elapsed, never ROS time subtraction.
float64 duration_ms
float64 capture_age_ms
float64 rgb_depth_skew_ms
uint64 payload_bytes
uint32 width
uint32 height
string encoding
# Robot pose or actual Nav2 goal in map frame when valid.
bool pose_valid
float64 x
float64 y
float64 yaw
~~~

</details>

<details>
<summary>SearchState.msg — msg</summary>

~~~msg
# Additive interface; existing TargetObservation/TargetEstimate/ControlState unchanged.
std_msgs/Header header
bool map_ready
bool active
string phase
string waypoint_id
string zone
uint32 scan_index
uint32 scan_total
bool prediction_valid
geometry_msgs/Point prediction
string detail
~~~

</details>

<details>
<summary>TargetEstimate.msg — msg</summary>

~~~msg
std_msgs/Header header
string target_id
bool valid
bool global_visible
bool local_visible
string selected_source
bool position_valid
geometry_msgs/Point position
bool local_valid
float32 distance_m
float32 bearing_rad
bool velocity_valid
geometry_msgs/Vector3 velocity
bool moving
builtin_interfaces/Time last_seen
~~~

</details>

<details>
<summary>TargetObservation.msg — msg</summary>

~~~msg
# Acquisition timestamp, not inference completion. frame_id: map (global), base_link (local).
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
# Optional depth acquisition stamp: required for local metric observations.
builtin_interfaces/Time depth_stamp
~~~

</details>

<details>
<summary>SetTrackingMode.srv — srv</summary>

~~~srv
# Operator enable/disable; not a velocity command.
bool enabled
---
bool success
string message
~~~

</details>

<details>
<summary>TrackTarget.action — action</summary>

~~~action
# Reserved for future bounded mission; starter exposes start/stop Trigger services instead.
string target_id
float32 timeout_sec
---
bool success
string message
---
string state
float32 distance_m
~~~

</details>

## 내부 Python 추적 전략 계약

[mini_tracking API](../mini_tracking/README.md): controller가 MotionHistory, SearchManager가 make_plan을 같은 프로세스에서 호출한다. 새 ROS topic, msg/srv/action, QoS, frame, launch 또는 속도 publisher를 추가하지 않는다.
