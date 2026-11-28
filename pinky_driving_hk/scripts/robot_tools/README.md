# 로봇 보조 도구 (로봇 ~/team5_ws 에 복사해서 실행)

| 파일 | 용도 | 예시 |
|---|---|---|
| loccheck2.py | initialpose 발행 + AMCL 위치·스캔-지도 일치율 확인 | `python3 loccheck2.py <map_dir> <초> <initpose 0/1> <idx> [yaw_deg] [x y]` |
| dumpscan.py | 최근 스캔을 /tmp/team5_scans.json 으로 저장 (map TF 필요) | `python3 dumpscan.py` |
| globloc2.py | (PC) 저장한 스캔으로 지도 전역 위치 찾기, 상위 후보 출력 | `python3 globloc2.py <map_dir> scans.json` |
| run_single_lap.py | 단독 1회 주행: enable → start → 감시 → disable, ~/team5_lap_trace.csv | `python3 run_single_lap.py robot_a` |
| odom_map.py | (PC) bag 의 odom+scan 으로 지도 직접 생성 (S02) | |
