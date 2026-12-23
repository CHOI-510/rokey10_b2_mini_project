# mini_tracking — RC카 상태 추정 및 탐색 전략

독립 Python 알고리즘 패키지. ROS 노드, 속도 명령, Nav2 action client는 생성하지 않는다.
`mini_controller` 프로세스 안에서 함수/클래스를 호출하며, 기존 관측/상태 토픽과 실행 명령은 그대로 유지한다.

## 개발 범위 (feat/tracking)
- `mini_tracking/ctrv.py`: RC카 map 좌표 이력·CV/CTRV 예측.
- `mini_tracking/search_strategy.py`: 검증된 탐색점의 가시성·예측 위치·경로 비용 기반 순위 및 스캔 heading.
- `tests/test_tracking.py`: 독립 알고리즘 검증. 신규 비교 알고리즘·테스트 추가 가능.
- `mini_control`의 FSM, SearchManager 실행 lifecycle, Nav2 취소, gate, recorder는 이 패키지의 소유가 아니다.

## Python API (기존 동작 유지)
| 호출 | 입력 | 출력 |
|---|---|---|
| `MotionHistory(cfg)` | 공통 search.yaml dict | 위치 이력 객체 |
| `add(t,x,y,source)` | 획득 시각 sec, map m, global/local | None |
| `estimate(now)` | ROS 시간 sec | None 또는 (x,y,vx,vy,velocity_valid), m/m/s |
| `predict(now)` | ROS 시간 sec | None 또는 (x,y), map m |
| `clear()` | 없음 | 이력 초기화 |
| `coverage_rank(p,cfg,global_negative)` | 검증 waypoint dict, search config, fresh global negative 여부 | 정수 우선순위 (낮을수록 먼저) |
| `make_plan(cfg,robot,prediction,global_negative,grid=None)` | search config, (x,y,yaw), 단기 예측 위치 또는 None, fresh global negative, StaticGrid 또는 None | list[ScanPose] |
| `plan_search(cfg,robot,prediction,global_healthy,grid=None)` | 기존 호환용 signature (global_healthy는 fresh negative 의미) | list[(x,y,yaw)] |

`ScanPose`: waypoint_id(str), zone(str), goal=(map x m, map y m, yaw rad).
실물 호출은 관제에서 검증된 StaticGrid를 전달한다. grid=None은 독립 시험/기존 호환 경로이며 실물 모션 승인 의미가 아니다.
과거 `mini_control.ctrv`, `mini_control.search_manager` 경유 import도 호환된다.

## 기본 알고리즘
- 1점: last position; 2점: CV; 3점 이상: 조건에 따라 bounded CTRV.
- 이력 만료/속도 상한/소스 전환을 그대로 적용. 예측은 RC카 존재 위치 가설이며 이동 Goal이 아니다.
- 탐색 시작 시 fresh 웹캠 미검출이면 blind → unknown → visible, 같은 그룹에서 예측 거리, 주행 경로 거리, ID 순.
- 후보는 검증된 waypoint/heading만 사용. SearchManager가 도착·dwell·distinct negative·generation/index·시간 한도를 관리한다.
- 현재 확률 분포 및 스캔 후 동적 재순위는 **미구현 확장 과제**. 추후 전략 API 확장 시 통합 담당자와 조율한다. 초기 미탐지 시 이력 없음은 정상이다.
- 실험은 기존 TargetEstimate/SearchState/RuntimeMetric 및 recorder를 사용. 별도 위치/정답 실측으로 오차 검증.

## 실행 및 검증
```bash
./run.sh test
./run.sh build
./run.sh fake scenario:=partition_hidden
```
ROS 없이 알고리즘 단위 검증 가능. Jazzy 빌드/Fake 실동작/실물은 현장 별도 확인.
[팀 개발 명세](../docs/TEAM_TASKS.md) · [ROS 계약](../docs/ROS_CONTRACT.md) · [실험 기록](../experiments/README.md)
