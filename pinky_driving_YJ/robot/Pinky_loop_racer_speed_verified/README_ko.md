# v5 (2026-11-26): 두 대 경기 연결판

**처음 읽을 것: [../../CHANGES_v5_ko.md](../../CHANGES_v5_ko.md)** (바뀐 점, ECC 리뷰 반영 목록, 실기에서 확인할 것)

- 속도: 평소 최고 0.15 m/s, DRS 활성일 때만 0.25 m/s(아래 예전 문서의 0.25 는 하드웨어 상한 기준).
- 로봇마다 ROS_DOMAIN_ID 분리: 로봇 A = 13, 로봇 B = 14. 브링업도 같은 도메인으로 띄웁니다.
- 카메라는 pinky_cam_pub 하나만 엽니다. run.py 가 자동으로 같이 띄우고(이미 떠 있으면 그대로 씀), 레이서는 `camera/image_raw/compressed` 를 구독만 합니다.
- 경기 모드 `--race`: race_bridge 가 PC 비전(출발등·깃발·사람)과 race_manager 결과로 속도 상한을 정하고, guard 도 같은 정지 신호를 직접 받습니다.

```bash
# 로봇 A (브링업도 ROS_DOMAIN_ID=13 으로)
bash ~/Pinky_loop_racer_speed_verified/scripts/start.sh --domain-id 13 --race
ROS_DOMAIN_ID=13 ros2 service call /loop/run std_srvs/srv/SetBool "{data: true}"
# 로봇 B
bash ~/Pinky_loop_racer_speed_verified/scripts/start.sh --domain-id 14 --race
# 혼자 시험(예전과 같은 동작, 출발등·사람 노드 없이): --race 를 빼면 됩니다.
# 연습 랩 후 스타트 라인 0.40 m 앞에 자동 정지: --practice-laps 2 (그다음 같은 자리에서 --race/--solo 로 다시 시작)
# 다른 팀과 단독 경기: --solo (race_manager 없이, CHANGES_SOLO_ko.md)
# --race 와 --solo 둘 다 라이다로 상대 핑키를 추적해 따라가기·추월·복귀, 상대와 5 cm 간격 (CHANGES_v6_ko.md)
```

---

맵으로 미리 학습한 파일: PRETRAIN_ko.md (pretrained/reference.json).
아루코 게이트 랩 판정 + 바퀴마다 속도·라인 학습: MARKER_LEARNING_ko.md (먼저 tools/camera_check.py 실행).
라즈베리파이 계산 최적화판: PI_OPTIMIZATION_ko.md (주행 판단 동일, 계산 약 8배 단축). 주행 전 tools/pi_benchmark.py 실행.

최신 시험: validation/SPEED_REPORT_ko.md. 최고속도 시험과 실제 학습 효과를 구분해 읽으세요.

# 랩 재인식·반복 학습 연결 검증판

최고속도 설정0.25m/s. 실제0.25m/s 반복주행은 검증하지 않았습니다. 카메라 미수신0.10,좁은통로0.04상한을 유지합니다.

최신검증: validation/LAP_LEARNING_REPORT_ko.md. 실제 계획기 연결6랩 인식/기준경로 저장/재로드 성공,34.9→최고33.6초(3.72%) 후 정체. 모든랩의단조개선/실기무정지를 보장하지 않습니다. 이전보고서는개발이력입니다.

압축을 /home/pinky에 해제한 뒤 로봇터미널에서:
```bash
bash ~/Pinky_loop_racer_speed_verified/scripts/start.sh
```
별도터미널:
```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
ros2 service call /loop/run std_srvs/srv/SetBool "{data: true}"
```
정지:
```bash
bash ~/Pinky_loop_racer_speed_verified/scripts/stop.sh
```
기존레이서는먼저정지하고Ctrl+C로종료합니다. 로봇bringup은유지합니다. 동시에레이서를실행하지않습니다.

검증재현:
```bash
cd ~/Pinky_loop_racer_speed_verified
OPENBLAS_NUM_THREADS=1 python3 -m unittest discover -s tests -q
OPENBLAS_NUM_THREADS=1 python3 validation/loop_test.py
```
저장위치: ~/pinky_loop_memory/integrated/reference.json. 마커정보미포함/마커검출미구현. 실제출발위치·방향을동일하게맞춰야합니다. 대칭환경의자동정렬은거부될수있습니다.
