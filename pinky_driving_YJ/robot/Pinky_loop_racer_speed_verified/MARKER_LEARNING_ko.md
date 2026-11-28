# 아루코 게이트 랩 판정 + 바퀴마다 학습

## 무엇이 바뀌었나
| 항목 | 원본 | 이번 버전 (`run.py` 기본값) |
|---|---|---|
| 한 바퀴 기준 | 출발(시동) 위치로 돌아옴 + 스캔 비교. **시계방향만** | 바닥 마커 ID 0·1을 잇는 **게이트 통과**. 방향 무관 |
| 출발 정렬 | 매번 같은 위치·방향에 놓아야 함, 대칭 트랙은 거부될 수 있음 | 게이트 기준 좌표. 출발점이 게이트 **뒤**이기만 하면 됨 |
| 오도메트리 방향 드리프트 | 누적 | 게이트를 지날 때마다 라이다 정합(ICP)으로 방향 재측정 |
| 속도 학습 | 랩당 +2%, 한 번이라도 급제동하면 그 랩 나머지 전체 취소 → 사실상 정체 | 구간별 상한 랩당 +20%(최대속도까지), 급제동은 그 앞 약 30 cm만 처리하고 계속 |
| 라인 학습 | 없음(첫 랩 경로 재생) | 측정한 좌우 여유폭 안에서 곡률을 줄이는 쪽으로 랩당 최대 2 cm 이동, 더 빠른 랩만 기준으로 채택 |
| 안전 검사 | 매 주기 충돌·가시성 검사, guard 감시 | **그대로**. 학습값은 상한/안내일 뿐 안전검사를 건너뛰지 않음 |

원래 방식이 필요하면 `--lap-source lidar --no-line-learning` 으로 실행하면 원본과 같은 판단으로 돕니다(검증함).

## 마커 배치
- `DICT_4X4_50`, ID **0**과 **1**, 6 cm. 출발선 바로 앞, 트랙 양 끝 바닥 (지금 배치 그대로 OK).
- 로봇은 게이트 **뒤** 0.4~0.6 m에서 **게이트를 정면으로 향하게** 놓으세요. 마커가 하나만 보이면 이때의 로봇 방향이 게이트 방향이 됩니다.
- 첫 통과(출발→게이트)는 준비 구간이고, 그 뒤 게이트를 지날 때마다 1랩입니다.
- 6 cm 바닥 마커는 대략 0.3~0.6 m 거리에서 인식됩니다(합성 영상 기준 0.3~0.7 m). 마커가 구겨지거나 반사되지 않게 붙여 주세요.

## 문제가 생기지 않게 막아 둔 것 (v3)
| 실제로 났던 문제 | 이제는 |
|---|---|
| `OTHER_CMD_VEL_PUBLISHER` (다른 프로그램 `gp_guard`가 /cmd_vel 발행) | `start.sh`가 시작 전에 점검. 남은 레이서는 자동 종료, 다른 프로그램은 **노드 이름과 후보 PID**를 보여 주고 시작 거부. 출발 거부 메시지에도 노드 이름 표시 |
| ID 0이 화면 밖이라 게이트가 안 만들어짐 | 마커 **하나만 보여도** 게이트 생성(로봇이 게이트를 향한 방향 사용). 나중에 다른 마커가 보이면 위치를 학습 |
| 카메라가 거꾸로 달림 | 마커 원근으로 자동 판정·보정 (`--camera-rotation 180`으로 고정 가능) |
| camera_node CPU 72% | 초당 10장만 처리 (`camera_fps`) |
| COMPUTE_OVERRUN | 계획 계산 약 8배 단축 (PI_OPTIMIZATION_ko.md) |

점검만 따로: `bash scripts/preflight.sh` (다른 /cmd_vel 프로그램 종료까지: `--kill-foreign`, y/N 확인)

## 실행 순서
1) **카메라 점검 (가장 먼저)** — 레이서는 끈 상태에서:
```bash
cd ~/Pinky_loop_racer_speed_verified
python3 tools/camera_check.py
```
출력 전체와 `~/pinky_loop_memory/camera_markers.jpg`(로봇 시점 사진)를 보내 주세요.
"카메라를 하나도 열지 못했습니다"가 나오면 실패 목록을 보내 주세요(라즈베리파이 카메라는 보통 picamera2 필요).

2) **계산 시간 점검**: `OPENBLAS_NUM_THREADS=1 python3 tools/pi_benchmark.py`

3) **주행** (기존과 같음):
```bash
bash scripts/start.sh --max-speed 0.20          # 처음엔 0.20 정도로
# 다른 터미널
ros2 service call /loop/run std_srvs/srv/SetBool "{data: true}"
bash scripts/status.sh
```
`/loop/status`에서 볼 것: `gate.reason`(GATE_OK여야 함), `gate.relocalized`, `markers_seen`, `camera_mount`,
`lap_status.reason`(WAIT_GATE → RECORDING → LAP_COMPLETE), `experience.lap_evaluation`, `experience.cap_mean`.

카메라 옵션: `--camera-rotation 180`(거꾸로 달린 카메라, 기본 auto가 마커로 자동 판정), `--camera-height 0.06`(자로 잰 렌즈 높이 m, 낮은 카메라에 권장),
`--camera-hfov 53.5`(OV5647 = 파이 카메라 v1). 낮은 카메라는 바닥을 비스듬히 보므로 0.5 m에서 수 cm 오차가 날 수 있습니다(게이트에는 충분).

옵션: `--no-line-learning`(속도만 학습), `--speed-step 0.1`(더 천천히 올리기), `--camera-x 0.04`(카메라가 로봇 중심보다 앞쪽 거리, m).

(선택) 카메라 보정: `python3 tools/camera_calibrate.py` (9x6 체커보드). 없으면 화각 62° 가정 + 마커로 높이·기울기 자동 추정.

## 시뮬레이션 검증 결과 (12랩, 2개 시드, 오도메트리 드리프트 1%/0.6°·m 포함)
| 트랙 | 1랩 | 마지막 3랩 평균 (라인+속도) | (속도만) | 충돌 | 놓친 랩 |
|---|---|---|---|---|---|
| 정사각 루프 30 cm 폭 | 28.7 s | 20.0~20.2 s | 20.4~21.0 s | 0 | 0 |
| 정사각 루프 40 cm 폭 | 32.3 s | 22.6~22.7 s | 22.6~22.8 s | 0 | 0 |
| 굽은 트랙 35 cm 폭 | 70.1 s | 45.8~48.8 s | 46.2~47.8 s | 0 | 0 |

- 정사각 40 cm의 22.6 s는 0.25 m/s 고정 주행 시간(22.7 s)과 같아 사실상 상한에 도달.
- 게이트 방향 오차는 12랩 동안 최대 5° 이내로 유지(ICP 재측정 없으면 랩당 약 2.4°씩 누적되어 7랩째 추종 실패했음).
- **솔직한 결론**: 랩타임 단축의 대부분은 속도 학습에서 나옵니다. 라인 학습의 추가 효과는 이 트랙들에서 측정 잡음 범위(±1~2 s) 안이며,
  해롭지는 않았습니다. 최고속도 0.25 제한과 계획기의 자체 코너 처리 때문으로 보입니다. 넓은 트랙일수록 효과가 커질 가능성은 있지만 검증하지 않았습니다.
- 재현: `OPENBLAS_NUM_THREADS=1 python3 validation/marker_learning_matrix.py square40 line 3` (결과 원본: `validation/marker_learning.jsonl`)

## 검증하지 않은 것 / 주의
- 실제 카메라 영상, 실제 Pinky 카메라 장착 위치·화각, 실제 트랙에서의 마커 인식률은 아직 모릅니다 → 1)의 결과가 필요합니다.
- 랩마다 반드시 빨라진다고 보장하지 않습니다. 느린 랩은 기준에서 제외되고, 기준은 가장 빨랐던 랩입니다.
- 실기에서 속도가 0.25에 가까워지면 꼭 손이 닿는 거리에서 지켜보세요. `stop.sh`가 비상 정지입니다.
- 학습 기록은 `~/pinky_loop_memory/integrated/reference.json`. 트랙이나 마커 위치를 바꾸면 이 파일을 지우고 처음부터 학습하세요.
- 이전(라이다 모드) 기준 파일은 마커 모드에서 자동으로 무시됩니다.

## 바뀐/추가된 파일
`frame_sources.py`(카메라 열기: picamera2→GStreamer→V4L2), `markers.py`(아루코 검출·바닥 위치·카메라 장착 자동추정),
`gate.py`(게이트 + ICP 방향 재측정), `line.py`(라인 최적화), `lap_observer.py`(MarkerLapObserver 추가),
`experience.py`(LineExperience 추가, 마커 모드 정렬), `camera_node.py`(`/loop/markers` 발행), `node.py`, `config.py`, `run.py`,
`tools/camera_check.py`, `tools/camera_calibrate.py`, `validation/marker_loop_test.py`, `tests/test_markers.py`, `tests/test_gate_lap.py`.
단위테스트 96개 통과(기존 82 + 신규 14). 한쪽 마커만 보이는 경우도 시뮬레이션 8랩 검증(놓친 랩 0, 충돌 0). 라이다 모드 계획기 판단은 원본과 비트 단위 동일(폐루프 24개 시나리오).
