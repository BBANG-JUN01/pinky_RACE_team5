# 1인 1로봇 레이싱 (백업안) — 레이스 브레인

팀원 한 명이 로봇 한 대를 맡아, **자기 전략 파일**로 다른 팀원 로봇과 경주하는 방식입니다.
중앙 조정기(race_pass_coordinator) 없이 **각 로봇이 자기 라이다로 상대를 찾아 스스로 판단**합니다.
로봇끼리는 통신하지 않습니다. PC 심판은 출발, 감시, 종료만 맡습니다.

## 구성

```
[로봇 A]  race_brain(전략 A) → lap_follower → RPP → guard → 모터      ← 자기 라이다로 상대 인식
[로봇 B]  race_brain(전략 B) → lap_follower → RPP → guard → 모터
[PC]      heartbeat 2개 + race_referee.py (동시 출발 · 접촉 감시 · 종료 시 disable)
```

| 파일 | 내용 |
|---|---|
| `src/pinky_gp_navigation/pinky_gp_navigation/race_brain_node.py` | 레이스 브레인 노드 (`ros2 run pinky_gp_navigation race_brain_node`) |
| `src/pinky_gp_navigation/config/brain/strategy_template.yaml` | 전략 파일 원본 (팀원별로 복사) |
| `src/pinky_gp_navigation/config/brain/strategy_robot_a.yaml`, `_b.yaml` | 기본 전략. A는 바깥 출발(`atk`), B는 안쪽 출발(`def`) |
| `scripts/race_referee.py` | PC 심판 |
| `scripts/sim_brain.sh` | PC 시뮬레이션 |

## 브레인이 판단하는 것 (0.1초마다)

1. **상대 찾기**
   - 스캔 점을 지도 좌표로 바꾸고, 벽에서 5 cm 이상 떨어진 점만 모읍니다.
   - 점들을 덩어리로 묶어 크기 2–22 cm인 가장 가까운 덩어리를 상대로 봅니다.
   - 경로 위로 투영해 앞뒤 거리와 좌우 위치를 구합니다.
2. **경주 규칙** (중앙 조정 방식과 같은 규칙을 각자 판단)
   - 따라가기: 앞차와 몸체 간격이 `follow_gap`보다 작으면 비례해서 감속하고, 5 cm 아래면 정지합니다.
   - 공격: 나란히 구간의 공격 창에서 앞차 몸체 간격이 `attack_gap`보다 작으면 왼쪽 벽 차선(atk)으로 갑니다.
   - 수비: 상대가 왼쪽 옆이나 뒤로 붙으면 오른쪽 벽 차선(def)으로 자리를 내줍니다.
   - 코너 진입: 결정 지점에서 앞선 쪽은 속도를 유지하고, 늦은 쪽은 0.04 m/s로 감속합니다. 동률(3 cm 이내)이면 수비가 우선입니다.
   - DRS: 검출선에서 앞차와 1.0 m 이내면, DRS 구간 동안 기본 속도 + 0.10 m/s(0.15 → 0.25 m/s, 11-27 합의)로 달립니다. 출발 후 반 바퀴 이상 달린 뒤부터(첫 바퀴를 마치는 검출선부터) 가능하고, 검출선 구간 안 어느 순간이든 앞차가 보이면 인정합니다(11-28 수정).
   - 정지 차량: 앞차가 2.5초 동안 움직이지 않으면, 나란히 구간에서 옆으로 비켜 지나갑니다.
3. **안전 브레이크** (최우선)
   - 몸체 폭 통로 안 전방 장애물(벽 제외)이 0.30 m보다 가까우면 감속하고, 0.11 m보다 가까우면 정지합니다.
   - 상대가 확실히 옆 차선에 있을 때(좌우 차 > 몸체 + 2 cm)만 상대를 브레이크 판단에서 뺍니다.
4. **결승 후**: 결승선을 지나 앞이 막혀 있으면 그 자리에서 종료(DONE)합니다.

## 팀원이 바꾸는 값 (전략 파일)

| 값 | 기본 | 의미 |
|---|---|---|
| `base_speed` | 0.15 | 기본 속도. **합의 상한 0.20** (guard 상한 0.25) |
| `attack` | true | 공격 여부 |
| `attack_gap` | 0.15 | 이 몸체 간격 안으로 붙으면 공격 시작 |
| `defend` | true | 상대가 붙을 때 자리 내주며 방어할지 |
| `follow_gap` / `min_gap` | 0.12 / 0.04 | 앞차 추종 간격 |
| `start_lane` | atk / def / main | 나란히 그리드면 바깥 atk, 안쪽 def. 한 줄 출발이면 main |

규칙값(`drs_bonus`, `drs_gap`, `yield_speed`, `tie_eps`, `stop_gap`)과 안전값(`brake_*`, `wall_mask_m`)은 합의값이라 바꾸지 않습니다.

## 시뮬레이션 결과 (2026-11-26, `track_wide_20261126_v1_sbs`)

| run | 조건 | 결과 | 로봇 최소 간격 | 접촉 / 재시도 |
|---|---|---|---|---|
| 2 | 같은 속도 0.15, 나란히 출발, 2랩 | 결정 지점 동률 → 공격 A 감속, B 1위 120.8 s, A 123.6 s | 8.6 cm | 0 / 0 |
| 4 | A 0.17 뒤 출발, B 0.13 앞, 2랩 | A가 2랩째 왼쪽 코너 구간에서 공격, 먼저 코너 진입 → B 감속 → **추월 성공**. A 1위 123.5 s | 4.9 cm | 0 / 0 |

- 로그: `evidence/S09/sim/brain_run*_coord.log`
- run 3(브레이크 개선 전)에서는 옆 차선의 상대에게도 브레이크가 걸려 추월하지 못했습니다(최소 간격 1.7 cm). 그래서 run 4에서 위 3번 규칙으로 고쳤습니다.

## 실물 실행 순서 (사람 상주, 처음엔 base 0.10으로 1랩 시험 권장)

1. 로봇에 코드를 올리고 빌드합니다(PC에서).
   ```bash
   rsync -a src/pinky_gp_navigation pinky@<로봇IP>:team5_ws/src/
   ssh pinky@<로봇IP> 'source /opt/ros/jazzy/setup.bash; cd ~/team5_ws && colcon build --packages-select pinky_gp_navigation'
   ```
   지도 폴더 `data/maps/track_wide_20261126_v1_sbs`도 `~/team5_ws/data/maps/`에 있어야 합니다.
2. 각 로봇에서 bringup, guard(fast), nav(sbs 지도, `nav2_race_fast.yaml`)를 실행합니다. 경주 실행 순서 1–5단계와 같습니다(`docs/DRIVING_PART_SUMMARY.md`).
3. 위치를 잡고(`loccheck2.py`), 그리드로 이동한 뒤, lap_follower를 실행합니다.
   `laps:=3 publish_initial_pose:=false auto_start:=false finish_index:=8 runoff_m:=1.2`
4. **각 로봇에서 브레인을 실행합니다.** 팀원이 자기 전략 파일을 넣습니다.
   ```bash
   ros2 run pinky_gp_navigation race_brain_node --ros-args --params-file ~/my_strategy.yaml \
     -p robot_id:=robot_a -p path_file:=$HOME/team5_ws/data/maps/track_wide_20261126_v1_sbs/path.json
   ```
5. PC에서 심판을 실행합니다(heartbeat 켜둔 상태).
   ```bash
   FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/pinky_gp_bringup/config/fastdds_peers_both.xml \
   ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET python3 scripts/race_referee.py
   ```
   두 로봇을 동시에 출발시키고, 행동 변화(ATTACK, DEFEND, YIELD 등)와 결승을 출력합니다. 끝나면 두 로봇을 disable합니다.
6. 상태 확인: `ros2 topic echo /robot_a/gp/brain/status` (상대 거리 `opp_along`, 행동 `act`, 사유 `why`)

## 시뮬레이션으로 전략 시험

```bash
export GUARD_LIN=0.25 GUARD_ANG=2.0 NAV_PARAMS=$PWD/src/pinky_gp_navigation/config/nav2_race_fast.yaml FINISH=8
M=$PWD/data/maps/track_wide_20261126_v1_sbs
# 나란히 출발, 기본 전략
SPEC="robot_a:91:8:atk robot_b:92:8:def" scripts/sim_brain.sh 2 - $M
# 한 줄 출발, 전략 값 덮어쓰기
BRAIN_robot_a="-p base_speed:=0.17 -p start_lane:=main" BRAIN_robot_b="-p base_speed:=0.13 -p start_lane:=main" \
  SPEC="robot_a:91:4 robot_b:92:12" scripts/sim_brain.sh 2 - $M
# 팀원 전략 파일 폴더 사용: STRAT_DIR=<폴더> (strategy_robot_a.yaml, strategy_robot_b.yaml)
```

## 한계와 주의

- **실물 2랩 시험 성공(11-27)**: 나란히 출발 → 코너 규칙으로 A 양보 → B 1위 121.9 s, A 126.4 s, 접촉 0. 실물 라이다에서는 옆 로봇이 폭 1–3 cm로만 보여서 `opp_min_ext` 0.008을 씁니다(시뮬 몸체보다 훨씬 작음). `brain/status`는 READY 동안 상대를 표시하지 않습니다.
- 두 브레인이 서로 다르게 판단할 수 있습니다(통신 없음). 이때는 안전 브레이크와 심판의 접촉 감시(13 cm)가 마지막 방어선입니다.
- `base_speed`가 높을수록 코너에서 RPP 재시도가 늘 수 있습니다. 0.17 정도까지 시뮬레이션에서 확인했습니다.
- 비전 연결: `vision_integration/README.md` (출발등 GO 출발, 깃발·사람 이벤트로 감속·정지·추월 금지). `-p vision_required:=true` 로 비전 끊김 시 감속.
