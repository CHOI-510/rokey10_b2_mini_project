# mini_bringup — 역할별 실행 및 공통 설정
team-wide 동일 config/system.yaml (토픽/frame/시간/속도/모델/map QoS).
config/search.yaml은 실제 맵 후 검증된 waypoints, webcam coverage/occlusions/visibility,
heading, dwell, search timeout 기입. config/fake_partition_search.yaml은 합성 Fake 전용.
```bash
./run.sh build
./run.sh control
./run.sh vision-global
./run.sh vision-local
./run.sh follow
./run.sh gui
./run.sh status
```
MINI_CONFIG, MINI_SEARCH로 현장 파일 지정 가능. ROS_DOMAIN_ID 및 Discovery Server는 팀
현장 확인. Fake 기본 격리 domain 179. 실물 robot output은 명시 enable 전까지 기본 Fake.

## V3 recorder default ON
control/fake launch record:=true, scenario:=..., output_dir:=experiments/runs.
Control run_kind:=real explicit; fake automatically fake. Per-role ROS_LOG_DIR unique unless
externally supplied. run.sh profile/result/plot/summarize/bag documented in experiments/README.md.

## 공통 연동 계약
장비별 실행 배치: [전체 시스템 아키텍처](../README.md#architecture). 토픽·QoS: [ROS 계약](../docs/ROS_CONTRACT.md).
