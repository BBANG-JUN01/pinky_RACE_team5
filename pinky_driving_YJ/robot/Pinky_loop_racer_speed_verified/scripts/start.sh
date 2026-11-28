#!/usr/bin/env bash
# Starts the racer DISARMED. Runs tools/preflight.py first (cleans up leftover racers,
# refuses to start if bringup is missing or another program publishes /cmd_vel).
# Use --skip-preflight to bypass the check.
# 경기 예) 로봇 A: bash scripts/start.sh --domain-id 13 --race   로봇 B: --domain-id 14 --race
# 연습 랩 후 그리드 정지 예) bash scripts/start.sh --domain-id 13 --practice-laps 2  (끝나면 Ctrl-C, 같은 자리에서 --race 로 다시 시작)
# 단독 경기(상대는 다른 팀 코드) 예) bash scripts/start.sh --domain-id 13 --solo   (DRS 허용: --drs)
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/setup.bash"
cd "$(dirname "$0")/.."
args=(); skip=0
prev=""
for a in "$@"; do
  if [ "$a" = "--skip-preflight" ]; then skip=1; else args+=("$a"); fi
  # 로봇별 도메인(A=13, B=14): 사전 점검도 같은 도메인에서 하도록 먼저 export
  if [ "$prev" = "--domain-id" ]; then export ROS_DOMAIN_ID="$a"; fi
  prev="$a"
done
if [ "$skip" = 0 ]; then
  if ! python3 tools/preflight.py --fix-racers; then
    echo "사전 점검에서 문제가 있어 시작하지 않았습니다. (점검 없이 시작: --skip-preflight)"; exit 1
  fi
fi
exec python3 run.py "${args[@]}"
