# shellcheck shell=bash
# go.sh / stop.sh 단계 함수. common.sh 다음에 source.
PY="${PINKY_FIELD_PY:-python3 $KIT/lib/ros_quick.py}"   # (시험용으로만 바꿈)
READY="$RUN/ready"; PREP_LOCK="$RUN/prep.pid"

alive() { [ -n "$1" ] && [ -d "/proc/$1" ]; }

# 1) 다른 경로로 출발시키던 것 정리: 대기 프로그램(go_wait.py), PC/로봇 race 스크립트
kill_strays() {
  local p; p=$(pids_of "$STRAY_RE")
  # shellcheck disable=SC2086
  [ -n "$p" ] && { say "다른 출발 경로 프로그램 정리: $p"; stop_pids $p; }
  rm -f "$HOME/GO"
}

kill_racer() {
  local p; p=$(pids_of "$RACER_RE")
  # shellcheck disable=SC2086
  [ -n "$p" ] && { say "이전 레이서 종료"; stop_pids $p; }
  rm -f "$READY"
}

# 2) 브링업: 하나만, 통신 설정(비동기·논블로킹) 들어간 상태로
bringup_pids() { pids_of "$BRINGUP_RE"; }

bringup_ok_env() {
  local e; e=$(env_of "$1")
  [ -z "$e" ] && return 2                         # 다른 사용자(systemd 등) → 확인 불가
  grep -q "^ROS_DOMAIN_ID=$DOMAIN\$" <<<"$e" || return 1
  grep -q '^RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS$' <<<"$e" && return 0
  grep -q '^FASTRTPS_DEFAULT_PROFILES_FILE=' <<<"$e" && return 0   # 어제 넣은 설정이면 그대로 씀
  return 1
}

# 부팅 때 자동으로 뜨는 브링업이면(사용자 systemd 서비스) 서비스째 멈춰야 다시 안 살아남
stop_user_units() {
  local pid unit
  for pid in "$@"; do
    unit=$(grep -o '[^/]*\.service' "/proc/$pid/cgroup" 2>/dev/null | tail -1)
    # 이름에 bringup 이 든 사용자 서비스만 (주피터 등 다른 서비스는 절대 안 건드림)
    if [[ "$unit" == *bringup* ]] && grep -q 'user@' "/proc/$pid/cgroup" 2>/dev/null; then
      say "자동 실행 브링업 서비스 $unit 멈춤 (키트가 설정 넣어 다시 켬)"
      systemctl --user stop "$unit" 2>/dev/null
    fi
  done
}

kill_bringup() {
  local p; p=$(bringup_pids)
  # shellcheck disable=SC2086
  [ -n "$p" ] && stop_user_units $p
  # shellcheck disable=SC2086
  [ -n "$p" ] && stop_pids $p
  sleep 0.5
  # 런치가 죽고 남은 노드(모터·라이다 중복 → 'Failed to read motor data' 원인) 정리. LED 서버는 둠.
  local q left=()
  for q in $(pids_of '/pinky_pro/install/'); do
    tr '\0' ' ' 2>/dev/null < "/proc/$q/cmdline" | grep -q 'led_server' || left+=("$q")
  done
  [ ${#left[@]} -gt 0 ] && stop_pids "${left[@]}"
  return 0
}

start_bringup() {
  say "브링업 시작 (통신 설정 적용)"
  setsid nohup bash -c "exec $BRINGUP_CMD" > "$LOG/bringup.log" 2>&1 < /dev/null 9>&- &
}

ensure_bringup() {
  local pids n rc
  read -r -a pids <<<"$(bringup_pids)"; n=${#pids[@]}
  if [ "$n" = 1 ]; then
    bringup_ok_env "${pids[0]}"; rc=$?
    if [ $rc = 0 ]; then say "브링업 정상 (그대로 사용)";
    elif [ $rc = 2 ]; then say "브링업이 자동 실행본이라 설정 확인 불가 → 그대로 사용";
    else say "브링업이 통신 설정 없이 떠 있음 → 설정 넣어 재시작"; kill_bringup; n=0; fi
  elif [ "$n" -gt 1 ]; then
    say "브링업이 ${n}개 떠 있음 (모터 충돌 원인) → 하나로 정리"; kill_bringup; n=0
  fi
  if [ "$n" = 0 ]; then
    [ "${#pids[@]}" -gt 0 ] && sleep 2      # 방금 끈 경우: 부팅 서비스가 되살리는지 봄
    read -r -a pids <<<"$(bringup_pids)"
    if [ ${#pids[@]} -gt 0 ]; then say "브링업이 자동으로 다시 떴음 (부팅 서비스) → 그걸 사용"
    else start_bringup; fi
  fi
  local out
  if out=$($PY sensors --timeout 20); then say "라이다·바퀴 신호 정상"; return 0; fi
  say "센서 신호 없음 ($out)"
  if [ -z "$FASTRTPS_DEFAULT_PROFILES_FILE" ]; then return 1; fi
  say "통신 설정 XML 없이 한 번 더 시도 (비동기 전송은 유지)"
  USE_DDS_XML=0; ros_env; kill_bringup; sleep 1; start_bringup
  if out=$($PY sensors --timeout 20); then
    touch "$RUN/no_dds_xml"; say "라이다·바퀴 신호 정상 (XML 없이, 다음부터도 XML 안 씀)"; return 0
  fi
  say "그래도 센서 신호 없음 ($out). 브링업 로그: $LOG/bringup.log"; tail -5 "$LOG/bringup.log"
  return 1
}

# 3) LED 서버 (몸통 불빛). 없으면 켬
ensure_led_server() {
  # 실행 중인 LED 서버 자체만 (명령줄에 'led_server' 글자만 든 셸·tail 등은 제외)
  if [ -n "$(pids_of 'lib/pinky_led/led_server|ros2 run pinky_led led_server')" ]; then return 0; fi
  say "LED 서버 시작"
  setsid nohup bash -c "exec $LED_CMD" > "$LOG/led_server.log" 2>&1 < /dev/null 9>&- &
}

# 4) LCD·LED 표시: 다른 LCD 프로그램(제조사 emotion_server, 팀원 display_node, 어제 연결본)은 끄고 키트 것 하나만
ensure_display() {
  local p; p=$(pids_of "$DISPLAY_RE")
  local mine; mine=$(pids_of 'field_display\.py')
  if [ -n "$mine" ] && [ "$p" = "$mine" ]; then return 0; fi
  # shellcheck disable=SC2086
  [ -n "$p" ] && stop_pids $p
  say "앞 LCD·몸통 LED 표시 시작 (팀 $ROBOT_LABEL 색)"
  setsid nohup python3 "$KIT/display/field_display.py" --ros-args -p "label:=$ROBOT_LABEL" \
    > "$LOG/display.log" 2>&1 < /dev/null 9>&- &
}

# 5) 출발 잠금 (go.sh 말고 다른 데서 온 출발은 되돌림)
ensure_arm_lock() {
  local ap; ap=$(cat "$RUN/arm_lock.pid" 2>/dev/null)
  if [ -n "$ap" ] && [ -d "/proc/$ap" ] && grep -q arm_lock "/proc/$ap/cmdline" 2>/dev/null; then return 0; fi
  # 옛 버전(pid 파일 없음)이 떠 있으면 내림
  local old; old=$(pids_of 'arm_lock\.py'); [ -n "$old" ] && stop_pids $old
  : > "$LOG/arm_lock.start"
  setsid nohup python3 "$KIT/lib/arm_lock.py" > "$LOG/arm_lock.out" 2>&1 < /dev/null 9>&- &
  local i; for i in $(seq 50); do grep -q 'arm_lock 시작' "$LOG/arm_lock.out" 2>/dev/null && break; sleep 0.1; done
  sleep 0.5   # 구독 연결 여유
}

# 6) 레이서: 정지 상태로 켜고 준비될 때까지
racer_args() {
  local help a
  help=$(cd "$RACER_DIR" && timeout 30 python3 run.py --help 2>&1) || { echo "ERR"; return 1; }
  RARGS=()
  for a in $RACER_ARGS; do
    if grep -q -- "$a\b" <<<"$help"; then RARGS+=("$a"); else say "  (이 레이서 버전에 없는 옵션 $a 는 뺌)"; fi
  done
  grep -q -- '--cam-pub-args' <<<"$help" && RARGS+=(--cam-pub-args "$CAM_PUB_ARGS")
  grep -q -- '--domain-id' <<<"$help" && RARGS+=(--domain-id "$DOMAIN")
  return 0
}

prep_racer() {   # 정지 상태로 준비 → $READY 기록
  local other; other=$(cat "$PREP_LOCK" 2>/dev/null)
  if alive "$other" && [ "$other" != "$BASHPID" ]; then wait_other_prep; racer_ready && return 0; fi
  echo "$BASHPID" > "$PREP_LOCK"
  kill_racer
  if [ ! -f "$RACER_DIR/run.py" ]; then say "레이서 폴더 없음: $RACER_DIR"; rm -f "$PREP_LOCK"; return 1; fi
  racer_args || { say "run.py 실행 실패 (파이썬 오류). 로그 확인"; rm -f "$PREP_LOCK"; return 1; }
  say "레이서 준비 (정지 상태): ${RARGS[*]}"
  (cd "$RACER_DIR" && exec setsid nohup python3 run.py "${RARGS[@]}" > "$LOG/racer.log" 2>&1 < /dev/null 9>&-) &
  local leader=$!
  local out
  if out=$($PY ready --timeout 45); then
    echo "$leader" > "$READY"; say "레이서 준비 끝 ($out)"; rm -f "$PREP_LOCK"; return 0
  fi
  say "레이서가 준비되지 않음 ($out). 로그 끝부분:"; tail -8 "$LOG/racer.log"
  rm -f "$PREP_LOCK"; return 1
}

wait_other_prep() {   # stop.sh 가 뒤에서 준비 중이면 끝날 때까지 기다림
  local p; p=$(cat "$PREP_LOCK" 2>/dev/null)
  alive "$p" || return 0
  say "뒤에서 레이서 준비 중 → 끝날 때까지 대기"
  local i; for i in $(seq 600); do alive "$p" || return 0; sleep 0.1; done
}

racer_ready() {   # 준비돼서 정지 상태로 대기 중인 레이서가 있나
  local p; p=$(cat "$READY" 2>/dev/null)
  alive "$p" && [ -n "$(pids_of 'pinky_loop_racer\.guard')" ]
}
