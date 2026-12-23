# SLAM map slot
Save map.yaml + map.pgm here after tomorrow's SLAM. Measure floor marks in actual map meters.
No placeholder occupancy map is supplied. Use scripts/calibrate_webcam.py with the real calibration CSV.
Copy map_coverage to mini_bringup/config/search.yaml webcam_coverage and choose safe, reachable waypoints in RViz.

v2: 왼쪽 시작 구역/칸막이 끝/반대편/사각지대의 실측 pose를 B가 Nav2로 확인한다.
A는 웹캠 유효 관측 영역과 가려지는 영역을 실제 영상으로 확인. C는 검증된 scan pose의
순서만 결정한다. real search.yaml은 안전하게 빈 목록으로 시작한다. 합성 좌표 복사 금지.
