# v2 validation — 2026-12-23
- Python unittest: **57/57 PASS**, including original 28 logic methods adjusted to explicit
  map/TF contract, 22 partition tests, 7 static interface/launch tests. See unit_test_results.txt.
- Existing message/service/action definitions checked byte-for-byte against v1 archive:
  **7/7 unchanged**. Added SearchState.msg; CMake includes it. Existing ControlState modes unchanged.
- Python AST / compileall / package.xml XML parser / YAML safe_load / bash -n: PASS.
- package README existence, launch console script declarations, topic uniqueness,
  fake/hardware output separation, empty real scan waypoints: static checks PASS.
- Synthetic occupancy math, approach across wall, no false hold, fake route LOS, occlusion-in-footprint,
  unreachable point filtering, negative vs stale/invalid, post-arrival negative distinct frames,
  search timeout, old result guard, reacquire and prediction hint: independent tests PASS.
- ROS 2 Jazzy unavailable in the offline validation environment: colcon build, generated ROS interface
  interoperability, ROS fake runtime/action cancellation, physical motion tests NOT RUN.
- Real map/calibration, actual topic/QoS/TF, YOLO weights/local projection hook, Nav2 parameters/remap
  not supplied or validated. No real waypoint coordinates inferred from photo.
- No physical success rate claimed. Static map checks are conservative approximations, not safety certification.
- Team distribution: A both camera detection/coordinate conversion; B Nav2/scan/actual motion following;
  C map tracking/CTRV/search ranking; system integration owns FSM/arbiter/bringup. See TEAM_TASKS.md.

# v3 validation — 2026-12-23
- Python unittest: 65/65 PASS (includes eight recorder tests). Latest raw log and
  machine-readable result: unit_test_results.txt and unit_test_summary.json.
- V2 interface definitions 8/8 byte-identical. RuntimeMetric.msg additive.
- Python compileall, YAML/XML parsing and bash -n: PASS.
- Offline synthetic smoke: trial finalization, outcome append, aggregate CSV, three
  PNG plots, host profile CSV generation: PASS. Synthetic trial marked invalid;
  no real performance or success result inferred.
- ROS 2 Jazzy unavailable in the offline validation environment. colcon build, live ROS fake recorder/diagnostic
  transport, cameras, GPU/Wi-Fi profile, actual Nav2/robot movement: NOT RUN.
- Actual local projection/inference hook and camera calibration require hardware integration and validation.
  See VISION_NETWORK.md and individual package READMEs.

## Documentation review
- Documentation revisions preserve executable code, interfaces and configuration byte-for-byte.
- Regression test: 65/65 PASS after documentation review.

## mini_tracking 패키지 분리 회귀
- `./run.sh test`: **70/70 PASS** (기존 65개 + 독립 package/API 회귀 5개).
- 기존 CTRV 파일과 탐색 전략 함수 본문, SearchManager lifecycle, FSM, Nav2 adapter, gate, ROS IDL 및 YAML 보존. 기존 Python import 경로는 호환 모듈로 제공.
- 로컬 테스트 증적: experiments/unit_tests/20261223T091948_unit_ae492a86/{test.log,summary.json}. 해당 실행은 오프라인 작업본에서 수행; 원격 CI 결과 아님.
- Jazzy 빌드, 생성 인터페이스 호환, ROS Fake 런타임 및 실물 센서/주행: **NOT RUN** (ROS 2 Jazzy 설치 없음). 현장 재현: `./run.sh build`, `./run.sh fake scenario:=partition_hidden`.
- 확률 분포 및 스캔 후 동적 재순위는 후속 구현 범위. 분리 PR에서는 기존 탐색 알고리즘을 변경하지 않음.

## 최신 프레임 처리 및 지연 계측 회귀
- `./run.sh test`: **82/82 PASS** (기존 70개 + latest-frame 7개 + mocked adapter 4개 + recorder 1개).
- 단일 대기 슬롯 overwrite/동시 생산 소비/종료/TTL, 실제 adapter Python 메서드(mock ROS/camera)의 stamp 보존·stale drop·정상 negative·미구현 silence 확인. ROS 런타임의 thread/QoS 검증은 별도 수행.
- 오프라인 테스트 증적: experiments/unit_tests/20261223T094354_unit_07e09d2c/{test.log,summary.json}. 원격 CI와 실물 결과 아님.
- 합성 recorder 이벤트를 사용한 runtime_fps.png/control_distance.png/map_trajectory.png 생성 smoke PASS. 실측 FPS, RTT, 무선 개선율 또는 미션 성공률로 해석 금지.
- 기존 검출/Homography 코드, local projection hook 및 관측 변환 코드 원문 보존, mini_control/mini_tracking/mini_navigation/mini_interfaces/mini_bringup 등 보호 패키지 byte 비교 PASS.
- ROS 2 Jazzy build, 실제 카메라/driver, GPU inference/네트워크, Fake ROS 통합 및 실물 모션 **NOT RUN**. `./run.sh build` 및 [VISION_NETWORK.md](VISION_NETWORK.md), [TEST_PLAN.md](TEST_PLAN.md)의 검증 절차로 현장 확인.
- 한국어 구성도 5종(패키지, 노드, 인터페이스, FSM, 장비 배치) DOT → SVG 재생성 일치 및 XML 파싱 PASS. 실제 카메라 배치(4070 USB 웹캠, 3060 OAK-D 수신)를 README 및 영상 네트워크 문서에 반영. 실제 GPU/카메라 통신은 미검증.
