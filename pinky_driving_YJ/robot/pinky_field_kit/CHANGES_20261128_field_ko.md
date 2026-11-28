# 현장에서 고친 것 (2026-11-28, 로봇 설치 전)

| 파일 | 무엇 | 왜 |
|---|---|---|
| `display/display_map.py` | 깃발을 낱말 단위로 판정 (`RED`/`RED_FLAG`) | `CHECKERED` 안에 `RED` 글자가 있어 체커기 때 LCD 가 빨간 깃발(RED) 화면이 됨 |
| `display/display_map.py` | 출발 전에는 빨간 깃발을 표시 안 함 | 어제 loop_lcd 와 같게: 출발 전은 늘 GRID READY (PC 깃발 감지가 빨강을 붙잡고 있어도 출발할 때 초기화됨) |
| `display/display_map.py` | '막혀 정지' 낱말을 어제 loop_lcd 와 맞춤 (`NO_OBSERVED_SAFE_PATH`, `PLANNER_HOLD`, `HEADING_GUARD_HOLD`, `SPEED_LIMIT_ZERO`, `RECOVERY*`, `BRAKING*`), `RACE_HOLD` 는 뺌 | 레이서가 실제로 내는 이유 이름. `RACE_HOLD` 는 깃발 화면이 맡음 |
| `display/display_map.py`, `field_display.py` | GREEN 알림 3초 (노랑/빨강 해제 직후) | 어제 lcd_bridge / 팀원 display_node 와 같은 동작이 키트에 빠져 있었음 |
| `display/display_map.py` | race/limit `finished` 로도 결승 화면 | race_solo 가 주는 값 |
| `lib/ros_quick.py` | `go`/`arm` 직전에 `vision/flag_reset`, `race/solo_reset` 발행 | 어제 race_arm.sh 가 하던 일. 안 하면 PC 깃발 감지·race_solo 에 남은 빨강 때문에 출발해도 안 움직임 |
| `lib/common.sh`, `kit.conf` | `DDS_XML` 로 통신 설정 파일을 고를 수 있게 | 아래 UDP 전용판을 kit.local.conf 에서 고르려고 |
| `dds/fastdds_robot_udp.xml` (새 파일) | UDP 전용 + 논블로킹 + 비동기 | 어제 이 Pi 에서 공유메모리가 새 프로세스에 /scan 을 안 넘김 (SCAN_TIMEOUT). 어제 쓰던 ~/fastdds_nb.xml 에 비동기 송신만 더함 |
| `tests/test_display_map.py` | 시험 5개 추가 (체커≠빨강, RED_FLAG, 출발 전 GRID READY, 막힘, GREEN) | |

로봇의 `~/.pinky_field/kit.local.conf` (키트 파일 대신 현장 값):

```
RACER_ARGS="--solo --laps 0 --drs --no-start-light --no-person"   # 어제 race_go.sh 와 같음 (랩 제한 없음, DRS)
DDS_XML="$KIT/dds/fastdds_robot_udp.xml"
```
| `lib/steps.sh` | LED 서버 확인을 실제 서버 프로세스로만 (`lib/pinky_led/led_server`) | 명령줄에 led_server 글자만 들어간 셸이 있어도 "켜져 있음"으로 보고 LED 서버를 안 켰음 (현장 점검에서 발견) |

## 즉시 출발 (2026-11-28 10:50, 사용자: "touch GO 보다 너무 느려")

원인 (field.log, 사용자 실행 10:43:58): go.sh 빠른 길도 /proc 전체 검색 여러 번 + `ros_quick.py armed`(새 rclpy, DDS 탐색) 로 5.8 s,
다시 `ros_quick.py go`(새 rclpy, 탐색 + PC 의 vision/flag_reset 구독 1 s 대기, 끝내 못 찾음) 로 13.7 s 에 출발.
새로 뜬 프로세스는 Wi-Fi 너머 PC 노드를 찾는 데 ~6 s 걸림 (상시 실행 arm_lock 기준 측정).

| 파일 | 무엇 |
|---|---|
| `lib/arm_lock.py` | 상시 실행 노드가 출발도 맡음: `~/.pinky_field/GO` 를 20 ms 마다 확인 → 미리 연결된 loop/run 클라이언트로 출발, 결과를 `go_result` 에. 2 s 넘은 GO 파일은 무시, 이미 달리는 중이면 무시. 깃발·경기 초기화(vision/flag_reset, race/solo_reset)는 레이서 준비가 확인되면 토픽마다 미리 보내고, 출발 순간에도 기다림 없이 한 번 더. 자기 pid 를 `arm_lock.pid` 에 |
| `lib/lock_rules.py` | GO 파일 판단 `GoTrigger` (ROS 없음) |
| `go.sh` | 빠른 길: ready 의 레이서 pid 와 arm_lock pid 가 살아 있으면 GO 파일만 만들고 결과(최대 1 s) 출력. ROS·python·/proc 검색 없음. 아니면 준비 후 같은 GO 로 출발 |
| `lib/steps.sh` | `ensure_arm_lock` 은 pid 파일로 확인, 옛 버전은 내리고 새로 띄움 |
| `lib/common.sh`, `lib/ros_quick.py` | 실행 폴더를 `PINKY_FIELD_RUN` 으로 바꿀 수 있게 (측정·시험용) |
| `tests/test_go_trigger.py` | 시험 6개 (새 파일 출발·삭제, 오래된 파일 무시, 달리는 중, 서비스 대기, 포기) |

측정 (로봇 Pi, 가짜 loop/run 서비스, 도메인 99, 5회): go.sh 시작 → 서비스 호출 18~40 ms, go.sh 끝 35~60 ms. 오래된 GO 파일은 무시됨.

## LCD 처음 상태 (10:53)
- `display/field_display.py`, `display_map.py`: `~/.pinky_field/ready` 에 새 레이서 pid 가 적히면 표시 상태를 처음처럼 지움 (출발 기록·랩·랩타임·깃발·GREEN) → GRID READY. 시험 1개 추가.

## 체커기 무시 (10:54, 레이서 코드 — 키트 밖)
- 원인: `race_rules.py` 는 체커를 출발등 GO 뒤에만 받는데, 11-27 부터 출발등 없이(`--no-start-light`) 달려서 GO 가 안 옴 → PC 가 체커를 봐도(오늘 10:45:00 0.80 m, 10:46:00 0.77 m, 매 바퀴 1프레임) 레이서가 무시. LCD 도 체커 화면이 한 번도 안 나옴.
- 고침: `~/Pinky_loop_racer_speed_verified/pinky_loop_racer/solo_rules.py` — 출발등 없는 경기면 실제 목격(`flag == checker`)으로 체커를 받음. 감지기에 남아 있던 CHECKERED 고정값만으로는 안 받음(출발 전 남은 값으로 한 바퀴 만에 끝나지 않게). 출발 때 race/solo_reset 으로 출발 전 목격은 지워짐.
- 시험 2개 추가, 레이서 시험 전체 200개 통과. 원본: `~/.pinky_field/backup_20261128_102946/solo_rules.py.orig`. PC 사본 `~/pinky_v6/pinky_gp_v6/drive/...` 에도 반영.
- 정지 상태 확인: 가짜 체커 목격 → race/limit `CHECKERED` → solo_reset → 원래대로.

## 체커 뒤 결승 (11:25, 사용자 규칙)
- "체커 보고 한 바퀴 더"가 아님: 체커를 보면 정상 속도로 계속 달리고, 그 뒤 **처음 출발선을 지나는 순간** 결승 정지(감속 0.06 m/s → 직선에서 정지 FINISHED_STOP) 시작. 최소 시간 조건 없음(출발선 바로 앞에서 봐도 그 통과로 끝). 출발 전에 남은 체커 값은 계속 무시.
- `solo_rules.py` `_lap`, 시험 갱신(201 통과). LCD: 체커 뒤 CHECKER 띠 → 출발선 지나면 FINISHED.
- 정지 상태 확인 (가짜 출발선·체커): 1바퀴 → 체커 목격(CHECKERED, 속도 그대로) → 다음 출발선(FINISH_COAST 0.06, finished) → 초기화.
