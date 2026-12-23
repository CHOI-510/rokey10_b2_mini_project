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
