#!/usr/bin/env bash
# 한 번만: 로봇(주피터 터미널)에서  bash ~/pinky_field_kit/install.sh
# - 기존 ~/go.sh ~/stop.sh ~/race_go.sh ~/race_arm.sh ~/go_wait.py 는 백업 후
#   ~/go.sh, ~/stop.sh 를 이 키트로 바꿈. race_arm.sh 는 막음(출발은 go.sh 하나로만).
# - 레이서 코드는 건드리지 않음.
set -u
KIT="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source "$KIT/lib/common.sh"
B="$RUN/backup_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$B"
echo "== Pinky 현장 키트 설치 ($KIT)"

for f in go.sh stop.sh race_go.sh race_arm.sh go_wait.py; do
  [ -e "$HOME/$f" ] && cp -a "$HOME/$f" "$B/" && echo "  백업: ~/$f → $B/"
done

# 레이서 폴더 찾기 (설정값이 없으면 홈에서 run.py 가 있는 Pinky 폴더)
if [ ! -f "$RACER_DIR/run.py" ]; then
  found=$(ls -dt "$HOME"/Pinky*/ 2>/dev/null | while read -r d; do [ -f "$d/run.py" ] && echo "${d%/}"; done | head -1)
  if [ -n "$found" ]; then
    echo "RACER_DIR=\"$found\"" >> "$RUN/kit.local.conf"; RACER_DIR="$found"
    echo "  레이서 폴더: $found (kit.local.conf 에 저장)"
  else
    echo "  [문제] 레이서 폴더(run.py)를 못 찾음. ~/.pinky_field/kit.local.conf 에 RACER_DIR=... 를 적어 주세요."
  fi
else
  echo "  레이서 폴더: $RACER_DIR"
fi

# 어제 race_go.sh 가 레이서에 준 옵션을 기록해 둠 (키트 옵션과 비교용)
if [ -f "$HOME/race_go.sh" ]; then
  grep -nE 'run\.py|start\.sh' "$HOME/race_go.sh" > "$B/race_go_racer_line.txt" 2>/dev/null
  echo "  어제 출발 스크립트의 레이서 실행 줄:"; sed 's/^/      /' "$B/race_go_racer_line.txt"
fi

# 출발·정지는 이 두 개로만
cat > "$HOME/go.sh" <<EOF
#!/usr/bin/env bash
exec bash "$KIT/go.sh" "\$@"
EOF
cat > "$HOME/stop.sh" <<EOF
#!/usr/bin/env bash
exec bash "$KIT/stop.sh" "\$@"
EOF
chmod +x "$HOME/go.sh" "$HOME/stop.sh"
# 다른 경로 출발 막기: race_arm.sh 는 안내만, go_wait.py 는 끔
if [ -e "$HOME/race_arm.sh" ]; then
  cat > "$HOME/race_arm.sh" <<'EOF'
#!/usr/bin/env bash
echo "race_arm.sh 는 막아 두었습니다. 출발은 bash ~/go.sh, 정지는 bash ~/stop.sh"; exit 1
EOF
  echo "  ~/race_arm.sh 막음 (원본은 백업)"
fi
[ -e "$HOME/go_wait.py" ] && mv "$HOME/go_wait.py" "$B/go_wait.py.disabled" && echo "  ~/go_wait.py 끔 (백업)"
p=$(pids_of "$STRAY_RE"); [ -n "$p" ] && kill $p 2>/dev/null && echo "  떠 있던 출발 대기 프로그램 종료: $p"
rm -f "$HOME/GO"

echo "== 점검"
ok=1
python3 -W ignore -m unittest discover -s "$KIT/tests" >/tmp/pinky_field_tests.txt 2>&1 \
  && echo "  키트 시험 $(grep -o 'Ran [0-9]*' /tmp/pinky_field_tests.txt) 통과" \
  || { echo "  [문제] 키트 시험 실패"; tail -15 /tmp/pinky_field_tests.txt; ok=0; }
python3 -c "import PIL" 2>/dev/null || { echo "  [주의] PIL 없음 → LCD 그림 못 그림 (sudo apt install python3-pil)"; }
ros_env 2>/dev/null
python3 -c "import rclpy, std_srvs.srv" 2>/dev/null && echo "  ROS 파이썬 정상" || { echo "  [문제] rclpy 없음"; ok=0; }
python3 -c "import pinky_interfaces.srv" 2>/dev/null && echo "  LED 서비스 정의 정상" || echo "  [주의] pinky_interfaces 없음 → 몸통 LED 못 켬"
python3 -c "import pinky_emotion.pinky_lcd" 2>/dev/null && echo "  LCD 드라이버 정상" || echo "  [주의] pinky_emotion LCD 모듈 없음 → 앞 LCD 못 켬"
[ -f "$RACER_DIR/run.py" ] && (cd "$RACER_DIR" && timeout 30 python3 run.py --help >/dev/null 2>&1) \
  && echo "  레이서 run.py 정상" || { echo "  [문제] 레이서 run.py 실행 안 됨"; ok=0; }
echo "  ROS 구현: ${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp (기본)}"
case "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" in *fastrtps*) ;; *) echo "  [주의] Fast DDS 가 아니라서 통신 설정 XML 은 효과 없음";; esac
[ $ok = 1 ] && echo "== 설치 끝. 출발: bash ~/go.sh   정지: bash ~/stop.sh" || echo "== 설치는 했지만 [문제] 줄을 먼저 해결해야 합니다."
