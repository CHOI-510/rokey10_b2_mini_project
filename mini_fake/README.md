# mini_fake — 격리 테스트
partition_fixture.py: 사진의 컨셉만 반영한 합성 지도(크기/좌표 실제 아님),
static wall, left robot, right RC target, camera LOS/FOV.
fake_world.py: same ROS contract, fake TF/map, camera observations, 간략 path action, fake motion.
```bash
./run.sh fake scenario:=partition_hidden
# 다른 terminal (same fake domain)
export ROS_DOMAIN_ID=179
./run.sh start
ros2 topic echo /mini/control/search
./run.sh stop
```
partition_global: 웹캠만 보임 / partition_loss: RC카가 칸막이 돌아 이동.
기존 global_only/local_only/handoff/loss_reacquire/lost도 유지. Fake robot은 /mini/fake/cmd_vel.
동작 예측 검증: tests/test_partition.py. ROS Action runtime 미검증, 실제 Nav2 시뮬레이터 아님.
V3 recorder default ON. RuntimeMetric synthetic_target_truth is explicitly fake-only, not real
ground truth or inference FPS. Repeated START/STOP yields unique trials.

## 공통 연동 계약
실물과 Fake 인터페이스의 구분: [ROS 계약](../docs/ROS_CONTRACT.md). 시나리오와 동작 흐름: [전체 README](../README.md#architecture).
