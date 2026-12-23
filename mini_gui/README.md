# mini_gui — 관제 모니터
dashboard.py: START/STOP, Mission/Control/Target/Health/SearchState.
map_overlay.py: RViz MarkerArray /mini/gui/map_overlay; 웹캠 coverage/occlusion, 검증 waypoint,
활성 scan pose, 현재 target 위치, CTRV prediction marker. 실제 map/TF display는 RViz 사용.
```bash
./run.sh gui
# Fake GUI는 same domain, fake search config 지정
export ROS_DOMAIN_ID=179
MINI_SEARCH="$PWD/mini_bringup/config/fake_partition_search.yaml" ./run.sh gui
```
Tk/ROS 환경 필요. 단순 개발용 GUI로 카메라 영상 전송/상용 UI는 미완.
V3 records independently of GUI. Recorder lifetime follows control/fake launch.
Use stored CSV and optional post-run plots rather than extra raw image subscriptions.

## 공통 연동 계약
GUI 구독 상태 및 운영자 서비스: [ROS 계약](../docs/ROS_CONTRACT.md).
