# Pinky GP v6.1 실주행 수정 (2026-11-27, 로봇 1대, 도메인 13)

v6 위에 실기에서 찾은 문제를 고친 판입니다. Pi의 `~/Pinky_loop_racer_speed_verified`와 같습니다.

## 결과
| 주행 | 결과 |
|---|---|
| 연습 랩(`--practice-laps 2`) | 70.3 → 63.7 s, 충돌 0, `GRID_STOP` 정지 위치는 선 12~15 cm 앞 |
| `--solo --no-opponent` 2랩 | 61.1 / 62.6 s, 끝나고 자동 감속·정지 |
| `--solo --no-opponent --drs-alone` 2랩 | 56.6 / 59.5 s, 직선 DRS 0.25 m/s(실측 약 0.24), guard 개입 28 → 1회 |
| cycle_ms | 중앙 33~38 ms, 최대 113 ms (한계 160), COMPUTE_OVERRUN 0 |

## 고친 것
1. **출발 = 앞코가 마커 선 위**(규칙). 선은 출발 자세에서 바로 잡고(`gate` 모드 `start`), 출발 때 본 벽 모양으로 라이다 보정(방향 ±18°, 앞뒤 ±0.35 m 탐색). 마커는 코너 출구에 있어서 주행 중에는 못 읽습니다. 예전 방식은 `--start-behind-line`.
2. 단독 경기 랩 계산: GO부터 1랩, 출발 직후 선 통과는 출발로 봄. 출발등 없는 시험(`--no-start-light`)에서도 랩을 셈(전에는 무한 주행).
3. 랩 끝에서 Pi가 약 0.4 s 멈추는 동안: 계측이 지워지지 않게, 명령을 먼저 보내고, guard 명령 대기 0.25 → 0.5 s(guard는 그동안 최신 라이다로 계속 검사).
4. 유령 상대: 벽판 끝을 움직이는 핑키로 잡던 문제. 추적 기준을 라이다 보정 위치로, 판정 0.05 m/s·0.8 s로 강화, 옆에 있는 물체엔 5 cm 가상 벽을 안 만듦. 그래도 남아서 혼자일 땐 `--no-opponent`.
5. 코너 움찔: guard가 플래너의 1.4~1.8 cm 코너 경로를 거부. 플래너는 벽 1 cm 그대로, guard는 최후 0.5 cm(`guard_clearance`).
6. 직선 좌우 흔들림: 회전 변화 감점 .025 → .06, 벽 3 cm 선호 .12 → .6.
7. 새 옵션: `--drs-alone`(혼자 연습, 1랩부터 직선마다 DRS; `--solo --no-opponent`와만 허용), `--no-opponent`, `--no-person`(시험용).

## 혼자 연습 명령
```bash
bash ~/Pinky_loop_racer_speed_verified/scripts/start.sh --domain-id 13 --solo --laps 2 --no-start-light --no-person --no-opponent --drs-alone
```
사전 점검이 DDS 탐색이 느려서 `/scan`·`/odom` 0 Hz로 자주 잘못 실패합니다. `ros2 topic hz`로 직접 확인한 뒤 `--skip-preflight`.

## 남은 것
- 상대 인식: 두 번째 핑키를 실제로 세워 두고 튜닝해야 함(지금은 코너에서 유령 상대가 나옴).
- 오도메트리 방향이 랩마다 10~35° 틀어져서 라이다 보정이 자주 거부됨. 바퀴 간격 보정이 필요해 보임.
- 랩 끝 작업 약 0.4 s 자체를 줄이기(지금은 guard가 버티게만 함).
