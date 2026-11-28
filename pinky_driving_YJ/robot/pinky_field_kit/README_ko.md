# Pinky 현장 키트 (2026-11-28)

로봇 레이서 코드는 그대로 두고, 출발·정지·통신·LED/LCD만 정리한 키트입니다.

## 도착해서 (한 번만)

1. 주피터(192.168.4.1:8888)에 `pinky_field_kit.zip` 업로드 (홈 폴더)
2. 주피터 터미널:
```bash
cd ~ && python3 -m zipfile -e pinky_field_kit.zip ~ && bash ~/pinky_field_kit/install.sh
```
마지막 줄이 `설치 끝`이면 됩니다.

## 시연

| 할 일 | 주피터 터미널 |
|---|---|
| 출발 (앞코를 체크줄에 맞추고) | `bash ~/go.sh` |
| 정지 | `bash ~/stop.sh` |
| 다 끄기 | `bash ~/stop.sh --all` |

- 엔터 없이 바로 출발합니다. 처음 한 번은 브링업까지 켜서 20~30초, 그다음부터는 `stop.sh`가 뒤에서 다음 출발을 준비해 둬서 1~2초입니다.
- 출발한 자리가 출발선입니다.

## 고친 것

1. **명령 안 쳤는데 출발·정지**: 출발은 `go.sh` 하나로만 됩니다. 다른 데서 온 출발(어제 `race_arm.sh`, `go_wait.py`, PC `race.sh`, 같은 네트워크의 다른 기기)은 출발 잠금(`arm_lock`)이 0.1초 안에 되돌리고, 누가 보낼 수 있었는지 `~/.pinky_field/logs/arm_lock.log`에 남깁니다. `race_arm.sh`는 막고 `go_wait.py`는 껐습니다(원본은 `~/.pinky_field/backup_*`). 다른 데서 온 **정지**는 안전한 쪽이라 막지 않고 기록만 합니다.
2. **Wi-Fi 혼잡 때 주행 중 멈춤**: PC가 영상·라이다를 받아 갈 때 Wi-Fi가 밀리면 로봇 송신이 막혀 로봇 안 전달(라이다·odom)까지 늦어지고 안전 정지가 걸렸습니다. 로봇 쪽 모든 프로그램을 비동기 송신 + 논블로킹 UDP + 로봇 안은 공유메모리로 띄웁니다(`dds/fastdds_robot.xml`, Fast DDS 2.14 규격 검사 통과). 브링업이 이 설정 없이 떠 있으면 설정 넣어 한 번 다시 켭니다. 브링업이 두 개면 하나로 정리합니다(어제 모터 충돌 원인).
3. **느린 시동**: 느린 사전 점검 대신 빠른 확인으로 바꿨고, 정지 뒤 다음 레이서를 미리 준비해 둡니다.
4. **LED·LCD**: 레이서와 같이 켭니다. 몸통 LED는 B팀 `#01DCE3`, DRS가 실제로 켜진 동안 초록. 앞 LCD는 팀원 화면 코드 그대로(대기 → 주행 랩·랩타임 → 노랑/빨강/체커 → DRS → 정지 → 결승). LED 서버가 꺼져 있으면 켭니다.

## 설정

`kit.conf` (현장에서 바꿀 값은 `~/.pinky_field/kit.local.conf`에 적으면 설치로 안 덮임)

- `DOMAIN=13`, `ROBOT_LABEL=B`
- `RACER_ARGS="--solo --no-start-light --no-person"` (레이서가 모르는 옵션은 자동으로 뺌)
- 카메라 품질 60 (Wi-Fi 부담 줄임)

## 로그

`~/.pinky_field/logs/`: `field.log`(단계), `racer.log`, `bringup.log`, `display.log`, `arm_lock.log`

## 아직 실물 확인 못 한 것

클라우드에는 ROS가 없어서 키트 시험 15개(출발 잠금, 화면 상태)와 가짜 로봇으로 go/stop 흐름만 돌려 봤습니다. 실제 로봇에서 처음 돌릴 때 확인할 것: 통신 설정 적용 후 센서 정상, LED 색, LCD 화면, 정지 후 빠른 재출발.
