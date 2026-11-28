#!/usr/bin/env bash
# 출발: 이것 하나만 치면 바로 출발 (엔터 없음).  bash ~/go.sh
# 로봇 앞코를 체크줄(출발선)에 맞춘 뒤 실행하세요. 출발한 자리가 출발선이 됩니다.
# 정지: bash ~/stop.sh
# ---- 빠른 길 (11-28): 레이서·arm_lock 이 떠 있으면 GO 파일만 만들고 끝. ROS·python·/proc 전체 검색 없음.
RUN="${PINKY_FIELD_RUN:-$HOME/.pinky_field}"
go_trigger() {   # $1 = 결과 기다릴 최대 횟수 (10 ms 단위)
  local i r
  rm -f "$RUN/go_result"; : > "$RUN/GO"
  for ((i = 0; i < $1; i++)); do
    if [ -s "$RUN/go_result" ]; then
      read -r r < "$RUN/go_result"; echo "$r"
      [[ "$r" == 출발!* || "$r" == 이미* ]] && return 0 || return 1
    fi
    sleep 0.01
  done
  echo "출발 결과 없음 (arm_lock 응답 없음)"; return 2
}
rp=$(cat "$RUN/ready" 2>/dev/null); ap=$(cat "$RUN/arm_lock.pid" 2>/dev/null)
if [ -n "$rp" ] && [ -n "$ap" ] && [ -d "/proc/$rp" ] && [ -d "/proc/$ap" ]; then
  if out=$(go_trigger 100); then
    rm -f "$RUN/ready"; echo "$out   정지: bash ~/stop.sh"
    echo "$(date '+%F %T') go.sh 빠른 길: $out" >> "$RUN/logs/field.log"; exit 0
  fi
  echo "$out → 준비부터 다시"
fi
# ---- 느린 길: 준비 안 됨 (처음 켤 때, 레이서가 죽었을 때)
KIT="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source "$KIT/lib/common.sh"; source "$KIT/lib/steps.sh"
ros_env
exec 9> "$RUN/go.lock"; flock -n 9 || { echo "go.sh 가 이미 실행 중입니다."; exit 1; }
echo "$(date '+%F %T') ===== go.sh =====" >> "$LOG/field.log"

kill_strays
wait_other_prep
if [ -n "$(pids_of 'pinky_loop_racer\.guard')" ] && [ "$($PY armed --timeout 2)" = armed ]; then
  say "이미 달리는 중입니다. 멈추려면 bash ~/stop.sh"; exit 0
fi
if racer_ready; then
  say "레이서가 준비돼 있음 → 바로 출발"
else
  ensure_bringup || { say "브링업/센서 문제로 출발 안 함"; exit 1; }
  ensure_led_server
  ensure_display
  prep_racer || { say "레이서 준비 실패로 출발 안 함"; exit 1; }
fi
ensure_led_server
ensure_display
ensure_arm_lock
out=$(go_trigger 400); rc=$?    # 방금 준비한 레이서면 loop/run 이 보일 때까지 arm_lock 이 최대 3초 기다림
if [ $rc = 0 ]; then
  rm -f "$READY"
  say "$out   정지: bash ~/stop.sh"
else
  say "$out"
  say "로그: $LOG/arm_lock.log, $LOG/racer.log, $LOG/bringup.log"
  exit 1
fi
