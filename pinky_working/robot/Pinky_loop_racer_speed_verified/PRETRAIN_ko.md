# 맵으로 미리 학습하기 (시뮬레이션 → 실기)

## 들어 있는 것
- `maps/map.pgm`, `maps/map.yaml`: 보내 주신 트랙 SLAM 맵 (1 cm/칸, 통로 폭 중앙값 34 cm, 가장 좁은 곳 27 cm)
- `pretrained/reference.json`: 이 맵에서 25랩 미리 학습한 결과 (시뮬레이션 최고 54.0 s)
- `tools/pretrain.py`: 맵/마커/출발 위치를 바꿔 다시 학습하는 도구

## ⚠ 가정한 것 (실제와 다르면 다시 학습해야 함)
| 항목 | 가정 |
|---|---|
| 출발 | 맵 원점 (0, 0), +x 방향(위쪽 직선을 오른쪽으로) |
| 주행 방향 | 위 직선 → 오른쪽 S자 → 아래 직선 → 왼쪽 직선 (시계방향) |
| 마커 | 출발점 0.40 m 앞, 통로 양쪽 벽에서 3 cm 안쪽: (0.40, 0.145), (0.40, −0.14) |
다르면 실제 값으로:
```bash
python3 tools/pretrain.py --map maps/map.yaml --start X Y 방향deg --marker0 X Y --marker1 X Y --laps 25 \
    --out pretrained/reference.json        # 라즈베리파이에서 약 10~15분 예상
```

## 실기에 넣기
```bash
cd ~/Pinky_loop_racer_speed_verified
mkdir -p ~/pinky_loop_memory/integrated
cp ~/pinky_loop_memory/integrated/reference.json ~/pinky_loop_memory/integrated/reference_backup.json 2>/dev/null
cp pretrained/reference.json ~/pinky_loop_memory/integrated/reference.json
bash scripts/start.sh --max-speed 0.20 --camera-hfov 53.5 --camera-height 0.06
```
- 실기에 그대로 쓰지 않는 것: 랩타임 기준(비워 둠 → 실기 첫 깨끗한 랩이 기준), 속도 상한(0.8배로 낮춤, `--max-speed`로 다시 제한).
- 첫 시간 측정 랩부터 학습된 경로·속도로 달리고, 이후는 평소처럼 랩마다 개선합니다.

## 시뮬레이션 검증 (학습과 다른 조건: 다른 시드, 출발 3 cm/4° 어긋남, 오도메트리 오차 반대 부호)
| | 1랩 | 8랩 평균 | 충돌 |
|---|---|---|---|
| 미리 학습 | 55.6 / 53.8 s | 57.8 / 56.6 s | 0 |
| 처음부터 | 69.1 / 70.3 s | 65.8 / 66.6 s | 0 |
→ 1랩 약 20 %, 8랩 평균 약 13 % 빠름. 랩마다 ±3~5 s 흔들림이 있습니다.

## 한계
- 시뮬레이션은 모터 지연·바퀴 미끄러짐·실제 카메라를 재현하지 않습니다. 실기에서는 더 느리고, 학습 경로가 그대로 맞지 않을 수 있습니다.
- 맵이 실제와 수 cm 이상 다르거나(벽을 옮김 등) 마커 위치 가정이 틀리면, 학습 경로가 벽 쪽을 안내할 수 있습니다.
  이때도 매 주기 충돌 검사는 그대로라 부딪히지는 않도록 막지만, 오히려 느려질 수 있습니다 → 그러면 reference.json을 지우고 처음부터.
- 이번 작업 중 하나 바뀐 기준: 학습 모드에서 "깨끗한 랩" 여유거리 기준을 1.5 cm → 1.2 cm(계획기 안전여유 1 cm + 2 mm)로 낮췄습니다.
  27 cm 폭 S자에서는 계획기 자체가 1.4 cm로 달려서, 예전 기준으로는 어떤 랩도 기준으로 채택되지 않았습니다.
