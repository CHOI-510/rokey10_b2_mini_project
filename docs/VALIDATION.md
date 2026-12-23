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
