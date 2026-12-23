# mini_project implementation rules
- Target RC car only; ignore dummy; no independent obstacle avoidance / RMF expansion.
- Respect package and file ownership in docs/TEAM_CONTRACT.md.
- Keep project interface fields and units unchanged unless coordinated. Shared config single source.
- No invented real map, calibration, model paths, device frames or success metrics.
- Never connect fake outputs to robot hardware. Hardware motion requires explicit robot-side opt-in.
- No controller/vision direct hardware cmd_vel publication. Sole arbiter at final output.
- Maintain timeout/HOLD on stale or invalid observations and cancellation before switching mode.
- CTRV prediction ranks validated search points only; no direct extrapolated hardware goal.
- Test pure logic with ./run.sh test; run colcon/ROS fake on actual Jazzy host; document results honestly.
- Preserve team member implementations. Keep changes narrow; no unrelated refactoring.

## v2 partition environment
- Actual walls are static SLAM occupancy, not a new dynamic obstacle avoidance feature.
- Never use synthetic map/waypoints on hardware; verify actual map topic and route, clearance, camera visibility.
- No false arrival across a wall. Local movement only with fresh metric observation, map/TF and clear aisle.
- Search requires a fresh local negative frame; dwell requires distinct post-arrival local negative stamps.
- Preserve existing interface fields, use additive SearchState. Team distribution docs/TEAM_TASKS.md.

## v3 필수 검증 증적 계약
- 신규 구현/수정 후 ./run.sh test 실행. exit 0만 성공. experiments/unit_tests/<run>/test.log,
  summary.json 경로를 PR/인수인계에 기록.
- 실제 ROS 환경에서는 colcon build 및 동작 검증 재현 명령, commit SHA, 환경/도메인,
  ROS log 경로, recorder session/trial_id, 실제 합격/실패/미검증을 기록. 단위 PASS로 실물 PASS 주장 금지.
- control/fake experiment_recorder 기본 ON 유지. 검증에서 record:=false 기본 사용 금지.
  모듈의 RuntimeMetric hook 및 공통 관측/상태를 유지, 기존 필드 변경 금지.
  로그 목적 원본 image_topic 추가 구독 금지. 값 없는 항목은 null/invalid, 임의 0값 생성 금지.
- 팀원이 직접 합의한 성공/실패 기준으로 ./run.sh result 기록. STOP/goal succeeded만으로
  전체 성공 자동 레이블 금지. Fake/real/단위 테스트 및 추정/실측 데이터 분리.
- 검증 종료 시 STOP, final output 확인에 충분한 시간 후 recorder 정상 종료,
  session_summary/trials JSON의 실제 생성/크기 확인. 중단 trial 보존, 이전 결과 덮어쓰기 금지.
- experiments/{runs,unit_tests,host_profiles,launch_logs,bags,summaries} Git ignored.
  삭제하지 말고 세션 단위로 팀 공유 경로에 복사. 소스 repo에 로그 대량 커밋 금지.
- 모델/실제 frame parameter/카메라 보정 적용 시 metadata/config 변경 이력 보존.
- ROS/하드웨어 없으면 NOT RUN, 환경 미비 문제와 다음 실행 명령 기록.
- 담당 작업 종료 전 README, 담당 README, ROS_CONTRACT/TEAM_TASKS/TEST_PLAN 최신화.
  새 노드/필드/명령 설명과 실제 구현 일치. 관련 없는 팀원 코드 수정 금지.

## 저장소 문서 작성 기준
- README, 설계 문서, 검증 보고서 및 PR에는 기술적 책임·인터페이스·재현 가능한 절차만 기록한다.
- 개인 일정, 개인 이름, 구성원의 선호, 내부 대화나 이전 프로젝트와 관련된 사적인 내용은
  기술 문서에 포함하지 않는다. 협업 역할은 모듈 또는 브랜치로 표기한다.
