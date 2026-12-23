# mini_vision — 고정 및 로봇 카메라 검출·좌표 변환
학습 데이터 대신 실시간 영상과 각각 best.pt를 사용. models/global/best.pt와
models/local/best.pt, model.names에 rc_car/dummy 실제 이름 확인. 모델/venv 경로는 YAML.
- global_detector.py: 외부 웹캠 YOLO bbox bottom contact → validated Homography → map x/y m.
  scripts/calibrate_webcam.py로 fit/check 점 분리, calibration 해상도 동일.
- local_detector.py: infer_and_project hook 직접 구현. RGB/depth 정합, intrinsics,
  depth units, camera optical→base TF at acquisition. x,y m와 depth timestamp 반환.
  현재 hook은 None을 반환하는 템플릿. RGB/Depth 실제 Hz/QoS/encoding 먼저 확인.
- 정상 미검출 frame만 detected=false. 검출 true + distance/position invalid는 false와 다름.
- 각자 global/local observation topic. dummy 클래스 무시; 비전 노드에 주행 명령 금지.
```bash
./run.sh vision-global
./run.sh vision-local
ros2 topic echo /mini/vision/global/observation
ros2 topic echo /mini/vision/local/observation
```
완료: truth point 위치 오차, metric/프레임/시간 검증, class 필터, negative/invalid 확인.
A는 관측 영역/사각지대 측정, C는 이력/CTRV 지원. 자세한 명령 root README.

## V3 timing contract (A)
Global/local wrappers send RuntimeMetric via MetricPublisher: keep hooks during integration.
frame_receive: timestamp/raw size/dtype bytes; frame_process: total callback elapsed.
Global model_inference: model.predict wall time. Local hook must emit same event around actual model
call. Unimplemented hook emits unavailable, never fake true/false. Separate depth receipts and valid
RGB-depth skew. Verify acquisition clocks. See docs/VISION_NETWORK.md.

## 공통 연동 계약
관측 메시지 필드·좌표·timestamp·실패 표현은 [ROS 인터페이스 3절](../docs/ROS_CONTRACT.md#3-메시지-필드와-유효성)을 따른다.
