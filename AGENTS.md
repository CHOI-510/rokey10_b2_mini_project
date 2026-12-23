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

## PR 작성 및 리뷰 계약 (모든 작업 에이전트 필수)
- PR은 승인 가능한 변경 단위로 분리한다. 시작 전에 최신 base SHA, 담당 브랜치 및 작업 범위를 확인한다. 기존 팀원 변경을 덮어쓰거나 임의로 main에 push/merge하지 않는다.
- 제목은 `type(scope): 핵심 추가 기능과 변경 목적을 명확한 한국어로 작성` 형식으로 작성한다. 예: `refactor(tracking): CTRV 및 탐색 전략 패키지 분리와 통합 계약 유지`. "update", "fix", "수정"처럼 범위가 불명확한 제목은 금지한다.
- PR 본문은 `.github/pull_request_template.md`의 모든 절을 실제 작업 내용으로 작성한다. 단순 요약 한 문장, 빈 체크박스만 남긴 본문, 확인하지 않은 PASS는 금지한다.
- 변경 배경 및 목적 → 세부 변경과 파일/노드별 역할 → 인터페이스 계약(토픽·타입·frame·단위·QoS·공통 설정, 변동 없으면 명시) → 기존 로직/호환성/제어권 영향 → 검증 표(PASS/FAIL/NOT RUN) 및 재현 명령 → 증적과 제한사항 → 리뷰 체크리스트 순서로 작성한다.
- 테스트 실제 명령/결과/로그 경로, base/head SHA, 실험 시 환경·도메인·session/trial ID를 남긴다. 로컬 결과는 원격 CI 성공이나 실물 성공으로 표현하지 않는다. 검증 불가 항목은 이유와 후속 재현 명령을 기록한다.
- PR 생성 직전 `git diff --stat`, `git diff --check`, 변경 파일 목록과 테스트 결과를 다시 확인한다. 본문과 실제 diff가 다르면 본문을 정정한다. 새 인터페이스/패키지/노드 변경 시 관련 README, 구성도, 계약 문서의 동시 갱신을 명시한다.
- 에이전트는 PR을 생성/업데이트한 뒤 실제 원격 링크·head SHA·base·상태·검증 한계를 반환한다. PR 생성 권한이 없으면 적용 가능한 패치/명령과 준비된 제목·본문을 제공하고 미생성 사실을 명시한다. 승인 및 merge는 저장소 관리자가 수행한다.

## 기능 단위 PR 분리 (필수)
- 하나의 PR에는 하나의 독립적으로 검증·머지 가능한 기능 또는 버그 수정만 포함한다. 기능의 테스트, 연동 파일, 문서, 최소 공통 설정은 같은 PR에 포함할 수 있다. 서로 독립적인 기능, 무관한 리팩토링/최적화는 별도 PR로 분리한다.
- 각 기능은 최신 origin/main에서 짧은 feat/<module>-<feature>, fix/<module>-<issue> 브랜치로 시작한다. 선행 PR이 필요한 경우 명시하고 선행 머지 후 최신 main 기반에서 후속 작업을 진행한다. 담당자별 대형 누적 브랜치 및 여러 미검증 기능을 한꺼번에 main에 넣는 작업은 금지한다.
- PR 본문에 독립 완료 기준, 변경 범위, 의존 PR, 기존 코드 보존 여부, 되돌리는 범위를 명시한다. 기능마다 ./run.sh test와 관련 런타임 검증을 수행하고 PASS/FAIL/NOT RUN을 별도로 기록한다. 검증되지 않은 다른 기능을 포함해 성공한 것처럼 보고하지 않는다.
