# 카메라 / GPU 배치 및 Wi-Fi 성능 확보
- RTX 4070 노트북: USB webcam 1920x1080 + YOLO/Homography + 관제/CTRV/GUI.
  CPU 여유 확인 후 Nav2. 원본 영상을 다른 노트북으로 보내지 않는다.
- RTX 3060 노트북: TurtleBot4 OAK-D RGB/Depth 수신, local YOLO, Depth/TF, Follow.
- 로봇: 센서/기본 safety/최종 velocity gate (실제 환경 검증).
- 두 팀 공용 Wi-Fi: ROS domain 분리는 Wi-Fi 대역폭 분리가 아니다. 같은 영상 원본 중복 구독/
  ros2 bag record -a 금지. 실제 부하 보고 배치 조정; 카메라 연결은 위 배치 기준이며 관제·Nav2 위치는 실측 후 조정한다.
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
- RGB subscriber는 Best Effort/Volatile/Keep Last 1 적용. Depth/CameraInfo는 기존 sensor QoS 유지. 실제 publisher 호환 확인. 기존 reliable 관측/
  ControlState 계약 유지. RuntimeMetric만 BEST_EFFORT 진단용.
- 초기 목표 global 관측 최대 10Hz (capture 수신 rate와 구분), local RGB 10Hz 및 유효 RGB-D 5Hz 이상 시도. 실제 depth에 맞춰
  저속 테스트. Timeout을 무작정 늘려 신선도 위조 금지.
- PC 시계 동기화 확인 (timedatectl, chronyc tracking 설치 시). Header delta는 RTT 아님.

## 각 PC 측정
~~~bash
ip -br link
NIC=wlan0  # 실제 NIC 이름으로 변경
./run.sh profile --label 3060_local --interface "$NIC" --duration 120
./run.sh profile --label 4070_global --interface "$NIC" --duration 120
~~~
host CPU/RAM/GPU(nvidia-smi 설치 시)/NIC total Mbps 저장. per-topic DDR/DDS bandwidth 아님.
수신 frame telemetry와 각 호스트 profile을 UTC/scenario 기준으로 모아서 비교한다.


## 최신 프레임 계측 및 지연 진단
| RuntimeMetric event | 의미 |
|---|---|
| frame_receive | 애플리케이션 수신 횟수, payload bytes, USB read 경과 시간(웹캠) |
| frame_queue_wait | single-slot에 들어간 뒤 처리 시작까지 로컬 monotonic ms |
| frame_drop | overwritten(대기 슬롯 교체), stale_before, stale_after; count/status를 기록 |
| model_inference | 기존 실제 predict 경과 시간 |
| frame_process | 처리 구간(ms); positive_valid/positive_invalid/negative만 발행 완료 관측 |
| rgb_depth_pair | local RGB 수신 시점에 보관한 depth snapshot의 signed skew, within_bounds/outside_bounds/missing_depth |

기존 runtime.csv, trials.json runtime_groups 및 runtime_fps.png에서 수신/출력/폐기 이벤트 수, queue wait p95, 처리 시간, timestamp age/skew를 확인한다. 주의: telemetry는 Best Effort라 event count는 수신된 증적이며 센서 또는 DDS의 정확한 손실률이 아니다. overwritten detail에는 buffer 시작 이후 누적 offered/taken/overwritten/pending 값이 있다. 센서 stamp와 호스트 시계가 동기화되지 않으면 age는 해석 불가이며 USB stamp는 host receipt (노출 시각 아님). queue wait은 로컬 monotonic으로 측정한다.

- raw 전송 자체가 낮으면 OAK-D 송신 측 해상도/FPS/압축/네트워크 검토를 별도 PR로 진행. 수신 PC에서 압축해도 이미 사용된 Wi-Fi 대역폭은 줄지 않음.
- TTL, ControlState, Nav2, 전체 ROS IDL, 추종 출력 계약 변경 금지. RGB queue 설정만 조정. Depth/CameraInfo 설정과 등록 방법은 유지.
- 검증 시 실제 장비 정지, 영상 소비자 하나부터 순차 실행. ros2 topic hz/bw도 한 번에 한 스트림에만 사용. 정상 관측을 처리한 뒤에만 detected=false. ROS 또는 카메라 장애시 예측값·미검출 위조 금지.
- 압축, 드라이버 FPS, CUDA 성능 변경은 이번 기능 범위 밖. PR 전후 동일 센서/모델/해상도/도메인/장비로 비교하고 실측 결과 기록.
