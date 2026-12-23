# 카메라 / GPU 배치 및 Wi-Fi 성능 확보
- RTX 3060 노트북: USB webcam 1920x1080 + YOLO/Homography + 관제/CTRV/GUI.
  CPU 여유 확인 후 Nav2. 원본 영상을 다른 노트북으로 보내지 않는다.
- RTX 4070 노트북: TurtleBot4 OAK-D RGB/Depth 수신, local YOLO, Depth/TF, Follow.
- 로봇: 센서/기본 safety/최종 velocity gate (실제 환경 검증).
- 두 팀 공용 Wi-Fi: ROS domain 분리는 Wi-Fi 대역폭 분리가 아니다. 같은 영상 원본 중복 구독/
  ros2 bag record -a 금지. 실제 부하 보고 배치 조정; 위 배치는 가정/권장이다.
- 영상 중복 GUI 구독 금지. 필요 시 별도 저해상도 2~5 FPS preview.

## 측정 및 최적화
기존 RGB 2Hz/Depth 0.62Hz는 과거 측정. 현재 704x704인지, dtype, CameraInfo/정합, FPS 재확인.
704x704 RGB8+16UC1의 10FPS raw payload 약 198 Mbps (오버헤드 제외).
~~~bash
ros2 topic list | grep -E 'oakd|image_raw|camera_info|compressed'
RGB=/robot6/oakd/rgb/image_raw
DEPTH=/robot6/oakd/stereo/image_raw
ros2 topic info -v "$RGB"
ros2 topic info -v "$DEPTH"
ros2 topic echo "$RGB" --once --field width
ros2 topic echo "$DEPTH" --once --field encoding
ros2 topic hz "$RGB"  # 하나씩 측정, 각 subscriber 대역폭 사용
ros2 topic bw "$RGB"
ros2 topic hz "$DEPTH"
ros2 topic bw "$DEPTH"
~~~
- raw rate 부족 시 robot-side image_transport 또는 실제 driver 지원 압축 검토.
  RGB JPEG, depth compressedDepth (16UC1/32FC1). 수신 후 압축은 전송량 개선 없음.
  Depth JPEG/단순 RGB 크기 resize 금지. 실제 압축 transport 및 타입 확인 후 별도 변경.
- webcam USB 1920x1080에서 aspect ratio 유지, YOLO imgsz=640/960 비교, Homography 원본 픽셀과 일치.
- RGB/depth align/sync 및 획득 stamp. 최신 frame, stale/invalid 시 HOLD.
- 센서 subscriber QoS publisher 호환 확인 후 Best Effort 작은 queue 검토. 기존 reliable 관측/
  ControlState 계약 유지. RuntimeMetric만 BEST_EFFORT 진단용.
- 초기 목표 global 10~15FPS, local RGB 10Hz 및 유효 RGB-D 5Hz 이상 시도. 실제 depth에 맞춰
  저속 테스트. Timeout을 무작정 늘려 신선도 위조 금지.
- PC 시계 동기화 확인 (timedatectl, chronyc tracking 설치 시). Header delta는 RTT 아님.

## 각 PC 측정
~~~bash
ip -br link
./run.sh profile --label 4070_local --interface <실제_무선NIC> --duration 120
./run.sh profile --label 3060_global --interface <실제_무선NIC> --duration 120
~~~
host CPU/RAM/GPU(nvidia-smi 설치 시)/NIC total Mbps 저장. per-topic DDR/DDS bandwidth 아님.
수신 frame telemetry와 각 호스트 profile을 UTC/scenario 기준으로 모아서 비교한다.
