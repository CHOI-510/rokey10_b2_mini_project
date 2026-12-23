# mini_common — 공통 타입과 정적 지도 전처리
공통 모듈 관리 범위. contracts.py의 Observation/usable/fresh, ros_observation.py 변환 계약,
geometry.py의 좌표/각도, config.py YAML, static_grid.py map/LOS/reachability/stand-off.
StaticGrid는 unknown/occupied/exterior를 차단, map origin의 회전과 resolution 반영.
Nav2의 실제 planner를 대체하지 않는다. 실측 robot footprint/clearance에 맞춰 yaml 조정.
테스트: ./run.sh test. 팀원 직접 하드코딩 금지; 공통 YAML 참조.
- experiment.py: ROS-free session/trial recorder; ros_metrics.py: best-effort diagnostic helper.

## 공통 연동 계약
공통 설정과 관측/제어 유효성: [상세 ROS 계약](../docs/ROS_CONTRACT.md).
