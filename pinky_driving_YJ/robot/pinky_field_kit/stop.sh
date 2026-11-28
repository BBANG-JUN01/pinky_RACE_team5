#!/usr/bin/env bash
# 정지: bash ~/stop.sh          → 바로 멈추고, 다음 출발이 빠르도록 뒤에서 레이서를 새로 준비해 둠
#       bash ~/stop.sh --all    → 멈추고 레이서·표시까지 다 끔 (브링업은 둠)
KIT="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source "$KIT/lib/common.sh"; source "$KIT/lib/steps.sh"
ros_env
echo "$(date '+%F %T') ===== stop.sh $* =====" >> "$LOG/field.log"
out=$($PY disarm --timeout 2); say "정지 ($out)"
if [ "$1" = "--all" ]; then
  kill_strays; kill_racer
  p=$(pids_of 'field_display\.py|arm_lock\.py')
  # shellcheck disable=SC2086
  [ -n "$p" ] && stop_pids $p
  say "레이서·표시 끔. 다시 출발: bash ~/go.sh"
  exit 0
fi
# 다음 출발을 바로 하려고: 경기 상태(랩·깃발)가 깨끗한 새 레이서를 정지 상태로 준비
( trap "" HUP; prep_racer >> "$LOG/field.log" 2>&1 ) < /dev/null &
disown
say "뒤에서 새 레이서 준비 중 (약 10~20초). 로봇을 출발선에 놓고 bash ~/go.sh 하면 바로 출발"
