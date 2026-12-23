# mini_navigation — Nav2 및 거리 기반 추종 제어
1. 실제 SLAM map 저장, AMCL/TF 확인. 검증된 Nav2 설정을 config/launch에 넣는다.
2. 실제 Action /robot6/navigate_to_pose 및 /robot6/map은 현장 확인 후 공통 YAML 반영.
3. Nav2 최종 속도 /mini/cmd_vel/nav2로 remap. 다른 노드 실물 cmd_vel 직접 publish 금지.
4. 목표 pose x/y/yaw, 벽 반대편 경로, 도착/cancel, heading scan 테스트. 실제 지도에서
   도달 가능한 waypoint 및 heading 목록을 search.yaml에 A/C와 같이 정의.
5. follow_math.py와 follow_controller.py: 로컬 거리/각도 기반 제어, deadband, 속도 제한,
   방향/거리/시간 유효성 체크. FOLLOW 아닌 경우 0, /mini/cmd_vel/follow로만 출력.
```bash
./run.sh follow
ros2 action list -t
ros2 topic info -v /mini/cmd_vel/nav2
ros2 topic info -v /robot6/cmd_vel
```
주행 모듈은 접근·스캔 pose 실행·연속 추종을 담당한다. 탐색 순위, FSM, CTRV는 mini_control의 계약을 사용한다.
실제 Nav2 launch/config 및 remap은 현장 팀 확인 필요. 기본 안전 및 costmap 유지.

## V3 validation evidence
Adapter records Nav2 request/terminal/cancel. Recorder receives nav/follow/final commands.
Keep common topics/config unchanged; actual hardware type verified. During actual scenario save
RUN_RECORD path/trial label, profile and launch log. Action success not full task success;
physically inspect motion and safety.

## 공통 연동 계약
Nav2 action, Follow 명령 및 제어권 전환은 [ROS 인터페이스 2절 및 4절](../docs/ROS_CONTRACT.md)을 따른다.
