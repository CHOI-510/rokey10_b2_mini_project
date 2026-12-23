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

## 공통 설정 Single Source of Truth (SSOT)
공통 설정 원본은 `mini_bringup/config/system.yaml`(시스템·토픽·frame·시간·속도·모델·카메라)과
`mini_bringup/config/search.yaml`(탐색·예측) 두 파일이다. 노드는 launch의 `config_file`/`search_file`
파라미터로 경로만 받고 `mini_common.config.node_config()`/`load()`로 읽는다. 새 설정 프레임워크를 만들지 않는다.
항목별 키 위치와 현재 미등록 항목은 [TEAM_CONTRACT.md 공통 설정 키 맵](docs/TEAM_CONTRACT.md#공통-설정-키-맵)을 따른다.
1. 여러 패키지가 쓰거나 통합에 영향을 주는 값(namespace·target ID·토픽/서비스/액션 이름·frame·class·모델/보정 경로·
   map/clearance·추종 거리/deadband/허용 오차·속도 상한·TTL/timeout/skew·탐색/dwell·예측·watchdog/모드 TTL)은 공통 config에 둔다.
2. 패키지 코드, 다른 YAML, launch에 같은 값을 다시 정의하거나 리터럴로 하드코딩하지 않는다. 동일 값의 다중 관리 금지.
3. 새 값이 필요하면 먼저 같은 의미의 기존 키를 찾는다. 있으면 그 키를 참조하고, 없을 때만 알맞은 공통 config에 추가한다.
4. 추가 시 키 이름, 자료형, 단위, 의미, 기본값, 사용 패키지를 YAML 주석과 ROS_CONTRACT.md 및 PR 본문에 기록한다.
5. 기존 키의 이름·단위·의미·기본값은 임의로 바꾸지 않는다. 변경은 통합(D) 리뷰를 받고 PR에 변경 전/후 값과 이유를 기록한다.
6. ROS parameter도 공통값은 launch 또는 기존 로더로 전달한다. `declare_parameter`/`.get(key, default)`로 상충하는 기본값을 만들지 않는다.
7. Fake와 Real은 동일 인터페이스와 로딩 방식을 쓴다. 환경 차이는 `fake_*search.yaml` 같은 명시적 파일이나 launch override로만 둔다.
   하드웨어 출력 opt-in(`hardware_enabled`)은 YAML이 아닌 로봇 측 launch 인자로 유지한다.
8. 필수 키 누락, 잘못된 자료형, 범위 밖 값은 기동 실패 또는 안전 정지(0 속도/HOLD)로 처리하고, 임의 기본값으로 계속 동작하지 않는다.
9. 알고리즘 내부 임시 변수나 한 모듈 안에서만 쓰는 튜닝값(예: 이력 버퍼 길이, 타이머 주기)은 공통 config로 옮기지 않아도 된다.
10. 다른 모듈의 하드코딩/중복을 발견하면 관련 없는 PR에서 고치지 않는다. 위치·영향·권장 수정만 기록하고 별도 fix PR로 분리한다.

## 모듈 경계 및 연결 규칙
- 담당 범위: A Vision `mini_vision`, B Navigation `mini_navigation`(SLAM/AMCL/Nav2 설정·launch),
  C Tracking `mini_tracking`, D 관제·통합 `mini_control`·`mini_common`·`mini_interfaces`·`mini_bringup`·`mini_fake`·`mini_gui`.
  Following(`mini_navigation/mini_navigation/follow_controller.py`, `follow_math.py`)은 B 또는 C 담당에 배정할 수 있으며
  패키지 위치는 바꾸지 않는다. 각 담당은 자기 범위를 우선 수정하고 다른 담당의 알고리즘·공통 인터페이스를 임의로 바꾸지 않는다.
- 공통 메시지는 mini_interfaces만 사용한다. 좌표계·단위·각도 부호(좌측 양수)·유효성 규칙은 docs/ROS_CONTRACT.md를 따른다.
- 데이터 흐름: Vision은 관측(TargetObservation)만 제공, Tracking은 예측과 탐색 우선순위만 반환, Control은 행동과 제어권을
  결정, Navigation(Nav2)과 Following은 승인된 모드에서만 주행 명령을 생성한다.
- Nav2 속도는 `/mini/cmd_vel/nav2`, Following 속도는 `/mini/cmd_vel/follow`. 최종 `/robot6/cmd_vel`은 velocity_arbiter만 발행한다.
- 기존 STOP, watchdog, command/mode TTL, stale HOLD, Nav2 취소 완료 후 모드 전환 조건을 제거하거나 완화하지 않는다.
- 공통 설정/인터페이스 변경 시 그 값을 참조하는 모든 모듈(grep 결과)을 PR에 영향 범위로 기록한다.
- 실물에서 이미 동작이 확인된 알고리즘은 공통 인터페이스에 맞춰 연결만 하고 불필요하게 재작성하지 않는다.
- SLAM, AMCL, EKF, Nav2 등 TurtleBot4/ROS 2 기존 기능은 재구현하지 않고 설정과 연동으로 사용한다.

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
- 공통 설정을 추가/변경한 PR은 키, 변경 전/후 값, 이유, 참조 패키지를 본문에 표로 적는다. 인터페이스나 공통 설정을 바꾸면 통합(D) 리뷰가 필수다. 자동 머지 금지.
- 리뷰 체크리스트에 다음을 포함한다: 공통 설정 참조 여부, 동일 설정값 중복 정의 여부, 하드코딩 여부, 메시지·토픽 계약 준수,
  좌표계·단위 일치, 다른 모듈 영향 범위, 기존 안전 로직 유지, 검증 결과(단위/Fake/실물 구분)와 미검증 항목.
