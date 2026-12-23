# 학습된 모델 이후 작업 (A/C)
학습 데이터 zip, confusion matrix, mAP 등은 학습/모델 비교 증빙이고 실행 입력이 아니다.
실행에 필요한 것: 카메라별 best.pt, 정확한 model.names, inference preprocessing/image geometry,
실시간 이미지, 카메라 보정 정보. A가 두 모델 추론 연결. C가 시간/검출 신뢰도/추적 연속성 검증 지원.

| 단계 | 해야 하는 일 | 출력/검증 |
|---|---|---|
| weight 선택 | webcam용/robot용 별도 best.pt, 검증셋 성능·실제 카메라 비교 | dummy/rc_car class 확인 |
| 실시간 inference | 실제 해상도, imgsz/전처리, timestamp acquisition 유지 | bbox/confidence/class, latency |
| global metric | bbox bottom-center 바닥 대응점, calibration resolution, Homography | map x/y m, 독립 검증점 오차 |
| local metric | RGB-depth 정합, intrinsics, unit, optical→base TF timestamp | distance/bearing m/rad, depth stamp |
| 관측 계약 | class rc_car, id rc_car_1, negative/invalid/stale 구별 | TargetObservation |
| 상태 추적 | map 이력 기반 속도·방향·CTRV; source switch jump 방지 | MotionHistory estimate/predict |
| 주행 | FSM이 모드 결정, Nav2/Follow가 실제 제어 | cmd streams → arbiter |

YOLO 단일 프레임 검출과 시간적 위치 추적은 구분한다. 한 RC카 평가이므로 우선 class/id로
대상을 고정하고 일정한 acquisition timestamp를 사용. 여러 RC카 식별이나 복잡한 ReID는 범위 외.
YOLO tracking id가 필요하면 C가 실시간 검출 연속성을 비교하되 관제 공통 target_id를 임의 변경 금지.
