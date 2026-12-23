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
frame_receive: timestamp/raw size/dtype bytes; frame_process: 처리 구간 elapsed (수신 및 queue wait 제외).
Global model_inference: model.predict wall time. Local hook must emit same event around actual model
call. Unimplemented hook emits unavailable, never fake true/false. Separate depth receipts and valid
RGB-depth skew. Verify acquisition clocks. See docs/VISION_NETWORK.md.

## 최신 프레임 파이프라인
- global: capture thread가 USB read 및 receipt stamp 획득 → LatestFrameBuffer(대기 1개) → 기존 10Hz timer가 한 프레임씩 YOLO/Homography. 해상도, 모델, 검출 기준 유지.
- local: subscriber queue KEEP_LAST 1 (RGB만) → RGB 시점의 depth/info snapshot → 단일 inference worker. depth/info callback은 추론을 기다리지 않음. 실제 `infer_and_project`는 여전히 팀 담당, None 반환 시 unavailable.
- 덮어쓴 frame 및 기존 TTL 초과 frame은 발행하지 않는다. 새 미검출 메시지 위조 금지. depth snapshot skew/TTL 상태는 진단용이며 기존 관측 유효성 검증 및 hook이 우선한다.
- worker thread의 hook은 동시에 한 번씩 실행된다. 모델은 한 번 로드해 재사용하고 callback과 공유 데이터 직접 수정 금지. ROS TF는 획득 시각 조회, 별도 executor 재진입 금지.
- 종료 시 buffer close, pending 폐기, bounded join. blocking driver/inference는 즉시 강제 종료되지 않을 수 있으며 종료 요청 뒤 결과를 발행하지 않도록 검사한다.
- 새 RuntimeMetric 이벤트 및 지연 해석은 [영상 네트워크 가이드](../docs/VISION_NETWORK.md). raw 영상 송신량, driver exposure latency 또는 무선 병목은 이 패치만으로 해결했다고 주장하지 않는다.

## 공통 연동 계약
관측 메시지 필드·좌표·timestamp·실패 표현은 [ROS 인터페이스 3절](../docs/ROS_CONTRACT.md#3-메시지-필드와-유효성)을 따른다.
