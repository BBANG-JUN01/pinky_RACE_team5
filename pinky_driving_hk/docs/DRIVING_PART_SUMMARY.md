# 주행 파트 정리 (2026-11-25 ~ 11-26)

Pinky GP 팀5에서 **주행 파트**가 한 일과 결과, 실행 방법, 남은 과제를 정리한 문서입니다.
세부 기록과 원자료는 `evidence/S0x/result.md`에 있습니다.

## 1. 맡은 역할

로봇이 트랙을 스스로 달리게 하는 부분 전체를 맡았습니다.

- 장비 확인: 토픽, TF, 센서 주기, 네트워크
- 안전 guard: 최종 모터 명령 관리, 정지, 비상정지
- 지도 제작과 경로 만들기
- Nav2 기반 바퀴 주행
- 두 대 경주
- 추월, DRS, 나란히 달리기, 코너 진입 규칙

## 2. 장비와 네트워크

| | robot_a | robot_b |
|---|---|---|
| IP | 192.168.204.40 | 192.168.204.83 (자체 핫스팟 192.168.4.1도 켜져 있음) |
| ROS_DOMAIN_ID | 17 | 13 |
| LED | 빨강 | 파랑 |
| 비고 | | `source ~/pinky_pro/install/local_setup.bash` 필요 |

- ROS 2 Jazzy, Raspberry Pi 5
- 라이다 /scan 10 Hz, 장착 방향 yaw 180°
- /odom 30 Hz
- 몸체 0.12 × 0.12 m
- 하드웨어 최고 속도: 바퀴 100 rpm × 반지름 0.027 m ≈ **0.28 m/s**
- PC에서 두 로봇을 같이 볼 때: `FASTRTPS_DEFAULT_PROFILES_FILE=src/pinky_gp_bringup/config/fastdds_peers_both.xml`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, ROS_DOMAIN_ID는 설정하지 않음
- 로봇 작업 폴더: `~/team5_ws` (src, config, data/maps). 주행 노드는 모두 **로봇에서** 실행하고, PC는 heartbeat와 경주 조정만 맡습니다. Wi-Fi 지연 때문에 이렇게 나눴습니다.

## 3. 구조

```
lap_follower (경로 구간 goal, 차선/속도 mode)
  → controller_server (RPP)
  → /<robot_id>/gp/cmd_vel/nav
  → gp_guard (속도 제한·timeout·E-stop)
  → /cmd_vel
  → pinky_bringup
AMCL (지도 위치 추정)  ·  PC: heartbeat 10 Hz + race_pass_coordinator (경주 규칙)
```

## 4. 단계별로 한 일과 결과

### S00 장비 확인
- /cmd_vel에 명령을 보내는 노드가 하나도 없는 상태임을 확인했습니다.
- 센서 주기, TF, 배터리를 확인했습니다.
- 카메라와 IMU는 bringup에 들어 있지 않습니다.

### S01 안전 guard (`src/pinky_gp_guard`)
- 시작 상태는 DISABLED입니다.
- 명령, 스캔, odom, heartbeat가 끊기면 정지합니다.
- 비상정지(E-stop)는 걸린 상태가 유지됩니다(latch). 해제 순서는 estop false → release → enable입니다.
- 출력 30 Hz, 단위 테스트 12개 통과
- 정지 거리 실측 (robot_b):
  - 0.20 m/s: 일반 정지 2.6 cm, E-stop 2.5 cm
  - 0.25 m/s: 일반 정지 4.4 cm, E-stop 3.3 cm

### S02–S03 지도와 경로
- slam_toolbox는 S자 구간에서 회전이 어긋났습니다. 그래서 odom 자세와 스캔을 직접 쌓고, 루프 닫힘은 ICP로 보정했습니다.
- `scripts/build_track.py`가 중심선 경로, 여유 검사, manifest 해시를 만듭니다.
- 현재 트랙은 `data/maps/track_wide_20261126_v1*`입니다. 지도 해시가 PC, A, B 세 곳에서 같습니다.

### S04 단독 주행 (`src/pinky_gp_navigation`)
- 닫힌 경로를 2.5 m 구간으로 나누고, 다음 구간을 미리 보내 이어 달립니다.
- 공통 결승선(`finish_index`), 결승 후 감속 구간(`runoff_m`), 랩 타임 기록을 넣었습니다.
- 고속 설정은 `nav2_race_fast.yaml`, `guard_robot_*_fast.yaml`(0.25 m/s, 2.0 rad/s)입니다.
- **단독 1바퀴: 0.08 m/s에서 128.7 s, 0.15 m/s에서 61.4 s**, 재시도 0

### S09–S10 두 대 경주, 추월, DRS (`scripts/race_pass_coordinator.py`)
- 경기선(main)과 추월선(pass)을 두고, DRS 구간은 마지막 코너 뒤부터 출발선까지로 잡았습니다.
- **DRS는 추월을 보장하지 않습니다.** 결정 지점에서 앞서지 못하면 공격을 취소합니다.
  - 같은 속도면 선두가 지킵니다.
  - DRS +0.05 m/s 정도의 속도 차가 있으면 추월할 수 있습니다.
- 앞차 따라가기:
  - 간격이 12 cm 아래로 줄면 비례해서 감속하고, 5 cm 아래면 멈춥니다.
  - 앞차가 멈춰 있으면 옆으로 피해서 지나갑니다.
- 나란히 동시 출발: 그리드는 출발선에서 0.4 m 앞(idx 8)이고, A가 바깥쪽, B가 안쪽에 섭니다.
- **코너 나란히 차선(`scripts/make_sbs_lanes.py`)**: 두 대가 각자 반대쪽 벽에 붙어 달립니다.
  - 왼쪽 코너와 윗 직선: 벽 여유 7 cm
  - 오른쪽 직선: 벽 여유 5 cm
- **코너 진입 규칙**: 직선 끝에서 먼저 코너에 들어가는 쪽은 그대로 달리고, 늦은 쪽은 감속합니다. 동률이면 자리를 지킨 쪽이 우선입니다. 지금은 시뮬레이션에서만 검증했습니다.

#### 실물 경주 결과 (3바퀴, 모두 접촉 0, E-stop 0)

| 경주 | 설정 | 1위 | 2위 | 비고 |
|---|---|---|---|---|
| 1 | 기본 0.08 / DRS 0.18, 시차 출발 | B 377.5 s | A 383.8 s | 서로 한 번씩 추월 |
| 3 | 기본 0.15, 나란히 동시 출발 | B 182.4 s | A 186.0 s | A의 DRS 시도 3회 모두 취소 (같은 속도라 선두 유지) |
| 4 | 기본 0.15, 코너 나란히 차선 | B 182.7 s | A 190.8 s | 출발 후 8 s 동안 위치 차 0.00 m로 나란히 주행 |

- 경주 2는 B의 heartbeat가 2초 넘게 끊겨 B가 멈췄고, A는 비상정지 거리 판정으로 정지했습니다. 충돌은 없었습니다. 이후 "앞차가 멈추면 완전 정지" 규칙을 넣었습니다.

## 5. 실물 경주 실행 순서 (사람이 반드시 지켜보기)

1. 두 로봇에서 bringup, guard(fast 설정), led_server를 실행합니다.
2. 두 로봇에서 nav를 실행합니다. `ros2 launch pinky_gp_navigation race_nav.launch.py robot_id:=robot_x map_dir:=~/team5_ws/data/maps/track_wide_20261126_v1_sbs params:=<install>/nav2_race_fast.yaml`
3. PC에서 heartbeat를 보냅니다. `ros2 topic pub -r 10 /robot_x/gp/heartbeat std_msgs/msg/Header`
4. 출발선에 A는 바깥, B는 안쪽으로 놓습니다. `scripts/robot_tools/loccheck2.py`로 initialpose를 주고, 스캔 일치율 95% 이상인지 확인합니다.
   - 위치가 크게 틀리면 `dumpscan.py` → `globloc2.py`로 찾습니다.
5. `scripts/stop_test.py --speeds 0.05 --modes zero --run 0.42 --no-return`으로 그리드까지 직진합니다.
6. 각 로봇에서 lap_follower를 실행합니다: `laps:=3 publish_initial_pose:=false auto_start:=false finish_index:=8 runoff_m:=1.2`
7. PC에서 `python3 scripts/race_pass_coordinator.py --path data/maps/track_wide_20261126_v1_sbs/path.json --base 0.15 --grid side`를 실행합니다.
   - 끝나면 coordinator가 두 로봇을 disable합니다.
8. lap_follower를 끌 때는 `ros2 run` 래퍼가 아니라 자식 프로세스(`.../lib/pinky_gp_navigation/lap_follower_node`)를 끕니다. 래퍼만 끄면 노드가 남아 중복 실행됩니다.

시뮬레이션은 `scripts/sim_pass.sh`로 돌립니다(환경변수 `SPEC`, `GUARD_LIN`, `NAV_PARAMS`, `FINISH`). 결과는 `/tmp/pinky_sim_pass/`에 저장됩니다.

## 6. 남은 과제와 주의점

- **코너 진입 규칙 실물 시험** (시뮬레이션만 통과)
- **robot_b heartbeat 끊김**이 가끔 2초를 넘습니다. 대책 결정이 필요합니다.
  - 가: timeout을 3초로 늘리기
  - 나: B의 자체 핫스팟 끄기
- robot_a가 오른쪽 직선(idx ~58, 경기선)에서 "collision ahead"로 멈췄다가 재출발한 일이 2회 있었습니다.
  - 장애물 지도 해상도를 1 cm로 바꾼 뒤 처음 생겼습니다.
  - 원인은 아직 확정하지 못했습니다.
- 로봇을 손으로 옮기면 AMCL이 위치를 잃습니다. 출발 전에 반드시 위치를 다시 잡아야 합니다.
- pinky_bringup 자체에는 cmd_vel timeout이 없습니다. guard가 죽으면 마지막 명령이 유지되니 사람이 지켜봐야 합니다.
- 원래 출발선 바로 뒤가 급코너라서 차선을 나눌 수 없습니다. 그래서 그리드와 결승선을 idx 8로 옮겼습니다.
- 로봇 sudo 비밀번호는 저장소에 넣지 않습니다.

## 7. 파일 안내

| 위치 | 내용 |
|---|---|
| `src/pinky_gp_guard/` | 안전 guard 노드와 설정 (`config/guard_robot_*_fast.yaml`) |
| `src/pinky_gp_navigation/` | lap_follower, track_builder, launch, `config/nav2_race_fast.yaml` |
| `scripts/race_pass_coordinator.py` | 두 대 경주 규칙 (DRS, 추월, 나란히 달리기, 코너 진입) |
| `scripts/make_pass_zone.py`, `make_sbs_lanes.py`, `draw_drs.py` | 차선, DRS 구간, 미리보기 생성 |
| `scripts/sim_pass.sh`, `sim_world.py` | 두 대 시뮬레이션 |
| `scripts/stop_test.py` | 정지 거리 측정, 그리드 이동 |
| `scripts/robot_tools/` | 위치 확인·전역 위치 찾기·스캔 저장 도구 (로봇 `~/team5_ws`에 복사해서 사용) |
| `data/maps/track_wide_20261126_v1_sbs/` | 현재 경주용 지도와 경로 (`sbs_preview.png`) |
| `evidence/` | 단계별 결과(`result.md`), 시뮬레이션과 실물 로그 |
| `docs/BRAIN_RACING.md` | **1인 1로봇 레이싱 백업안** (레이스 브레인, 심판, 전략 파일) |
| `vision_integration/` | **비전 연결** (출발등·깃발·사람 → 브레인·심판, 돌발 이벤트 주입기) |
