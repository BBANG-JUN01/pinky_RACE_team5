# shellcheck shell=bash
# 공통: 설정·ROS 환경·로그·프로세스 도우미. go.sh / stop.sh 가 source 한다.
KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN="${PINKY_FIELD_RUN:-$HOME/.pinky_field}"; LOG="$RUN/logs"; mkdir -p "$LOG"
# shellcheck source=/dev/null
source "$KIT/kit.conf"
[ -f "$RUN/kit.local.conf" ] && source "$RUN/kit.local.conf"   # 현장에서 바꾼 값 (설치로 덮어쓰지 않음)

ros_env() {
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  # shellcheck source=/dev/null
  [ -f "$HOME/pinky_pro/install/setup.bash" ] && source "$HOME/pinky_pro/install/setup.bash"
  export ROS_DOMAIN_ID="$DOMAIN"
  # Wi-Fi가 막혀도 로봇 안 전달(라이다·odom → 레이서)이 기다리지 않게: 보내기는 비동기, 소켓은 논블로킹
  export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
  if [ "${USE_DDS_XML:-1}" = 1 ] && [ ! -f "$RUN/no_dds_xml" ]; then
    # DDS_XML: kit.local.conf 에서 바꿀 수 있음 (예: UDP 전용 dds/fastdds_robot_udp.xml)
    local xml="${DDS_XML:-$KIT/dds/fastdds_robot.xml}"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$xml"
    export FASTDDS_DEFAULT_PROFILES_FILE="$xml"
  else
    unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
  fi
  for k in OPENBLAS_NUM_THREADS OMP_NUM_THREADS MKL_NUM_THREADS; do export "$k"=1; done
}

T0=${EPOCHREALTIME/./}
say() {
  local now=${EPOCHREALTIME/./} d
  d=$(( (now - T0) / 100000 ))
  printf '[%3d.%ds] %s\n' $((d / 10)) $((d % 10)) "$*"
  echo "$(date '+%F %T') $*" >> "$LOG/field.log"
}

# pid 목록 (자기 자신·부모 제외). $1 = 정규식 (cmdline 전체에 대해)
pids_of() {
  local re="$1" p cmd out=()
  for p in /proc/[0-9]*; do
    p=${p#/proc/}
    [ "$p" = "$$" ] || [ "$p" = "$PPID" ] || [ "$p" = "$BASHPID" ] && continue
    cmd=$(tr '\0' ' ' 2>/dev/null < "/proc/$p/cmdline") || continue
    [ -n "$cmd" ] || continue
    if [[ "$cmd" =~ $re ]]; then out+=("$p"); fi
  done
  echo "${out[@]}"
}

# 정중하게(SIGINT) → 3초 → SIGKILL
stop_pids() {
  local pids=("$@") p i
  [ ${#pids[@]} -eq 0 ] && return 0
  kill -INT "${pids[@]}" 2>/dev/null
  for i in $(seq 30); do
    local alive=0
    for p in "${pids[@]}"; do [ -d "/proc/$p" ] && alive=1; done
    [ $alive = 0 ] && return 0
    sleep 0.1
  done
  kill -KILL "${pids[@]}" 2>/dev/null; sleep 0.2
}

env_of() { tr '\0' '\n' 2>/dev/null < "/proc/$1/environ"; }

RACER_RE='pinky_loop_racer\.|Pinky_loop[^ ]*/run\.py|[^ ]*run\.py .*--(solo|race)|pinky_cam_pub\.py'
STRAY_RE='go_wait\.py|race_arm\.sh|pinky_race/race\.sh'
DISPLAY_RE='lcd_bridge|field_display\.py|display_node|emotion_server|loop_lcd|lcd_loop'
BRINGUP_RE='launch pinky_bringup|bringup_robot\.launch'
