# 모듈별 개발 계약 및 인터페이스 관리

공통 담당자가 mini_interfaces, mini_common, mini_control, mini_bringup을 관리한다.
팀원들은 아래 지정 파일의 내부 구현만 교체한다. 토픽/타입/단위/프레임을 변경해야 하면
먼저 공통 담당자와 합의하고 인터페이스 PR을 별도로 만든다. 다른 팀원 코드 직접 변경 금지.

| 담당 | 직접 수정할 파일 | 완료 조건 |
|---|---|---|
| A 양쪽 비전/좌표 | mini_vision/mini_vision/ 내 global_detector.py, homography.py, local_detector.py, maps/lab 보정 파일 | 웹캠 map + OAK-D base 좌표, 미검출과 invalid 구분 |
| B SLAM/Nav2/Follow | mini_navigation/config/, launch/, mini_navigation/mini_navigation/ 내 follow_math.py, follow_controller.py, maps/lab SLAM 지도 | map/TF, action, remap, 접근·scan pose·추종 실물 확인 |
| C 추적/예측/탐색 | mini_tracking/mini_tracking/ 내 ctrv.py, search_strategy.py의 make_plan/coverage_rank | CV/CTRV 위치 예측, waypoint 순위 비교; 제어권이나 FSM 수정 금지 |
| 시스템 통합 | mini_interfaces, mini_common, controller_node, mission_fsm, goal_manager, adapter, velocity_arbiter, mini_bringup, mini_fake, mini_gui | 계약과 제어권 고정, 회귀 및 통합 |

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
- 시스템 설정은 mini_bringup/config/system.yaml 단일 원본. 전 PC 동일한 버전을 사용.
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
