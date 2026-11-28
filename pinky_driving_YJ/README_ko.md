# Pinky Driving YJ (2026-11-28 11:34 스냅샷)

> GitHub에는 모델 가중치 `pinky_v2.pt`를 포함하지 않습니다. YOLO 기능을 사용하려면 원본 ZIP의 `pc/pinky_project_vision/models/pinky_v2.pt`를 같은 상대 경로에 복사한 뒤 아래 배치 절차를 따르세요.

지금 실제로 쓰는 코드만 모았습니다. 로그, 백업, 시험 결과물, 캐시, 안 쓰는 옛 스크립트(`race_arm.sh`, `go_wait.py`, PC `race.sh`, 사람 감지, 출발등)는 뺐습니다.

11:00 묶음 이후 바뀐 것: `solo_rules.py`(체커 깃발 정지), `test_solo.py`, 키트 `CHANGES_20261128_field_ko.md`.
같은 시각 로봇을 고치는 작업이 진행 중이라, 그 뒤에 바뀐 파일은 이 묶음에 없을 수 있습니다.

## 주행 방식

- **YJ**는 `Pinky_loop_racer_speed_verified`의 자체 주행 제어를 사용합니다. 카메라의 아루코 게이트로 랩을 판정하고, 라이다로 주행 여유폭을 확인하면서 랩별 기준 주행 라인과 구간 속도를 학습해 활용합니다.
- **HK**는 지도에 미리 만든 경로와 차선을 사용합니다. `race_brain`이 상대 차에 따라 차선·속도·DRS를 결정하고, `lap_follower`가 경로 구간을 Nav2에 전달합니다. [HK 주행 코드 안내](../pinky_driving_hk/README_주행코드.md)
- **공통 연동**으로 두 방식 모두 같은 비전(깃발 인식)과 LED·LCD 구성을 연결했습니다. YJ 폴더에는 PC 비전 코드와 로봇 표시 연동 코드가 들어 있습니다. HK 폴더에서 사용하는 공통 연동 코드는 HK 전체 프로젝트 묶음에 들어 있습니다.

## 들어 있는 것

| 위치 | 설치 위치 | 내용 |
|---|---|---|
| `robot/Pinky_loop_racer_speed_verified/` | 로봇 `~/` | 레이서 본체 (`run.py`). `validation/`은 시뮬레이터 코드만 (결과 파일 뺌) |
| `robot/pinky_field_kit/` | 로봇 `~/` | 출발 `go.sh` / 정지 `stop.sh`, 출발 잠금, DDS 설정, 앞 LCD·몸통 LED |
| `robot/config/kit.local.conf` | 로봇 `~/.pinky_field/` | 현장 값 (`--laps 0 --drs`, UDP 전용 DDS) |
| `robot/pinky_loop_memory/integrated/reference.json` | 로봇 `~/pinky_loop_memory/integrated/` | 지금 트랙에서 배운 주행 경로 (선택) |
| `pc/pinky_race/vision.sh` (+`jx.py`) | PC `~/pinky_race/` | PC 비전 한 줄 켜기/끄기 |
| `pc/pinky_project_vision/vision/`, `models/pinky_v2.pt` | PC `~/pinky_project_vision/` | 중계(pc_relay), 깃발 감지, 상대 핑키 YOLO |

## 로봇 설치 (한 번)

아래 경로는 GitHub의 `pinky_driving_YJ/` 기준입니다. 로봇과 PC에서 각각 해당 폴더를 홈 디렉터리에 준비하세요.

```bash
cd ~ && cp -r pinky_driving_YJ/robot/Pinky_loop_racer_speed_verified pinky_driving_YJ/robot/pinky_field_kit ~/
mkdir -p ~/.pinky_field ~/pinky_loop_memory/integrated
cp pinky_driving_YJ/robot/config/kit.local.conf ~/.pinky_field/
cp pinky_driving_YJ/robot/pinky_loop_memory/integrated/reference.json ~/pinky_loop_memory/integrated/   # 같은 트랙일 때만
bash ~/pinky_field_kit/install.sh
```
마지막 줄이 `설치 끝`이면 됩니다. 필요: ROS 2 Jazzy, `~/pinky_pro` (브링업·LED·LCD 패키지), python3-pil.

## PC 설치 (한 번)

```bash
mkdir -p ~/pinky_race ~/pinky_project_vision
cp pinky_driving_YJ/pc/pinky_race/* ~/pinky_race/
cp -r pinky_driving_YJ/pc/pinky_project_vision/* ~/pinky_project_vision/
```
필요: ROS 2 Jazzy, 비전 venv `~/pinky_worlds/.venv_yolo` (ultralytics, opencv). 다른 경로면 `vision.sh`의 `PY=` 줄을 고칩니다.

## 실행

1. PC를 로봇 Wi-Fi `pinky_d39c`에 연결하고 `bash ~/pinky_race/vision.sh` (끄기: `bash ~/pinky_race/vision.sh stop`)
2. 로봇 앞코를 출발선에 맞추고 로봇에서 `bash ~/go.sh`
3. 정지 `bash ~/stop.sh`, 다 끄기 `bash ~/stop.sh --all`

로그: 로봇 `~/.pinky_field/logs/`, PC `~/pinky_project_vision/logs/`

## 확인한 것

노트북에서 문법 검사 전부 통과, 레이서 시험 202개 통과(1개 건너뜀), 키트 시험 27개 통과. 실제 로봇 주행은 이 묶음으로 다시 해 보지 않았습니다.
