# mini_interfaces — 공통 메시지·서비스·액션 계약
전 팀 동일 버전으로 빌드. 필드/단위/Topic 변경 금지.
- TargetObservation: A global(map meter), A local(base m/rad, RGB+depth timestamp).
- TargetEstimate: selected sensor 및 map 위치/속도. MissionState: desired phase.
- ControlState: arbiter에 부여된 HOLD/NAV2/FOLLOW lease. SearchState v2: scan progress + map ready + prediction.
- HealthState: freshness/TF/Nav2/fault. SetTrackingMode + Trigger start/stop.
- TrackTarget.action 예약 정의이며 서버 미제공.
```bash
./run.sh build
ros2 interface show mini_interfaces/msg/TargetObservation
ros2 interface show mini_interfaces/msg/SearchState
```
기존 인터페이스 필드는 유지하며 SearchState 및 RuntimeMetric을 추가한다. docs/ROS_CONTRACT.md 참고.
- RuntimeMetric v3 additive best-effort timing, image payload, status & pose. Not used for decisions.

## 공통 연동 계약
모든 IDL 원문과 필드별 사용 규칙: [ROS 인터페이스 명세](../docs/ROS_CONTRACT.md).
