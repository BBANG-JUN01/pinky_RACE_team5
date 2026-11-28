# Pinky Driving HK (2026-11-28)

로봇이 지도 위 경로를 따라 스스로 달리고, 라이다로 상대 차를 보고 차선과 속도(따라가기·공격·수비·DRS)를 고르는 코드입니다.
두 코드 모두 Pinky 주행용입니다. HK는 지도에 미리 만든 경로와 차선을 Nav2로 추종합니다. YJ는 자체 레이서로 주행하며 아루코 게이트로 랩을 판정하고, 랩별로 기준 주행 라인과 구간 속도를 학습합니다. [YJ 주행 코드 안내](../pinky_driving_YJ/README_ko.md)

두 방식 모두 같은 비전(깃발 인식)과 LED·LCD 구성을 연결했습니다. HK에서 사용하는 공통 연동 코드는 전체 프로젝트 압축(`pinky_project_hk.zip`)에 있습니다. 이 폴더에는 HK 주행에 필요한 코드와 지도, 도구를 담았습니다.

## 구조

```
race_brain (판단: 차선·속도·DRS, 0.1초마다)
  → lap_follower (경로를 2.5 m 구간으로 잘라 Nav2 에 전달, 랩 계시)
  → Nav2 controller (RPP, 바퀴 속도 계산)
  → guard (속도 상한·끊김 정지·비상정지, 바퀴로 가는 유일한 관문)
  → /cmd_vel → 바퀴
노트북: heartbeat(10 Hz) + race_referee(출발 버튼 대기·감시·종료)
```

## 폴더

| 위치 | 내용 |
|---|---|
| `src/pinky_gp_navigation/` | `race_brain_node.py`(판단), `lap_follower_node.py`(경로 주행), `track_builder.py`, `launch/race_nav.launch.py`, `config/nav2_race_fast.yaml`, `config/brain/strategy_robot_{a,b}.yaml`(전략 파일) |
| `src/pinky_gp_guard/` | 안전 guard 노드, `config/guard_robot_{a,b}_fast.yaml` (최고 0.25 m/s) |
| `src/pinky_gp_bringup/config/` | 노트북용 Fast DDS 피어 파일 (`fastdds_peers_robot_a.xml` 만 사용) |
| `src/pinky_gp_core`, `pinky_gp_interfaces`, `pinky_gp_recon` | guard·지도 도구가 쓰는 공통 코드와 메시지 |
| `scripts/team5_up.sh`, `go.sh`, `team5_down.sh` | 경기 준비 / 출발 / 끄기 |
| `scripts/race_referee.py`, `pair_start.py` | 심판 (노트북) |
| `scripts/robot_tools/` | 출발선 위치 맞추기(`loccheck2.py`) 등 로봇 보조 도구 |
| `scripts/sim_brain.sh`, `sim_world.py` | PC 두 대 시뮬레이션 |
| `scripts/build_track.py`, `make_sbs_lanes.py`, `draw_drs.py`, `stop_test.py` | 지도·차선 만들기, 미리보기, 정지 거리 측정 |
| `data/maps/track_wide_20261126_v1_sbs/` | 경기용 지도와 경로·차선(`path.json`) |
| `docs/` | `BRAIN_RACING.md`(브레인 규칙), `DRIVING_PART_SUMMARY.md`(주행 파트 정리), `DECISIONS.md`(결정 이력) |
| `tests/` | guard·경로 구간·트랙 빌더 단위 테스트 (28개) |

## 주요 값 (전략 파일 `strategy_robot_a.yaml`)

| 값 | 현재 | 뜻 |
|---|---|---|
| `base_speed` | 0.15 | 평소 속도 m/s |
| `drs_bonus` / `drs_gap` | 0.10 / 1.0 | DRS 검출선에서 앞차 1.0 m 안이면 DRS 구간 동안 0.25 m/s (팀 합의값) |
| `follow_gap` / `stop_gap` | 0.12 / 0.05 | 앞차 몸체 간격 12 cm 안이면 비례 서행, 5 cm 안이면 정지 |
| `attack_gap` | 0.15 | 나란히 구간에서 이 간격 안이면 공격 차선 |
| `brake_far` / `brake_stop` | 0.30 / 0.11 | 안전 브레이크 (바꾸지 않음) |
| `start_lane` | A=atk, B=def | 나란히 출발 차선. 혼자 시험은 `START_LANE=main` |

## 실행 (로봇 A, 노트북 1대)

```bash
cd ~/pinky_ws/src/pinky_race_team5     # 전체 프로젝트 폴더에서 (비전·LCD 폴더 필요)
scripts/team5_up.sh                   # 로봇 B 노트북: ROBOT=robot_b scripts/team5_up.sh
scripts/go.sh                         # 출발
scripts/team5_down.sh                 # 끄기 (로봇 정지 포함)
```

로봇 쪽 작업 폴더는 `~/team5_ws` 입니다. 코드를 바꾸면 로봇의 `~/team5_ws/install/...` 에 같은 파일을 복사하고, 주행 노드를 다시 켭니다
(주행 중에는 로봇에서 `colcon build` 하지 않습니다 — Nav2 가 끊깁니다).

## 시뮬레이션

```bash
export GUARD_LIN=0.25 GUARD_ANG=2.0 NAV_PARAMS=$PWD/src/pinky_gp_navigation/config/nav2_race_fast.yaml FINISH=2
BRAIN_robot_b="-p base_speed:=0.13" SPEC="robot_a:91:0 robot_b:92:9" \
  scripts/sim_brain.sh 2 - $PWD/data/maps/track_wide_20261126_v1_sbs
```

## 테스트

```bash
PYTHONPATH=src/pinky_gp_guard:src/pinky_gp_navigation:src/pinky_gp_core:src/pinky_gp_recon python3 -m unittest discover -s tests
```

## 11-28 변경

- **DRS 첫 기회 복구**: 출발선(idx 0)에서 출발하면 1바퀴를 돌고 검출선(idx −12)에 닿을 때 진행 값이 아직 0바퀴라
  `lap > 0` 조건에 막혀 첫 바퀴 끝의 DRS 가 켜지지 않았음 → 출발 후 반 바퀴 이상 달렸으면 판정.
  또 검출선 구간(약 15 cm)의 첫 순간 한 번만 앞차를 보던 것을, 구간 안 어느 순간이든 앞차가 1.0 m 안이면 인정
  (라이다 상대 검출이 순간적으로 끊기는 경우 대비). 노란 깃발 중에는 그대로 DRS 금지.
- `team5_up.sh`: `START_LANE` 환경 변수 (기본은 전략 파일 값).

## 안전

- 로봇이 달릴 때는 사람이 항상 지켜봅니다. guard 가 죽으면 마지막 명령이 유지될 수 있습니다.
- 노트북은 `fastdds_peers_robot_a.xml`(자기 로봇만) 을 씁니다. `_both` 는 다른 로봇 신호가 섞입니다.
- 비밀번호는 이 압축에 없습니다.
