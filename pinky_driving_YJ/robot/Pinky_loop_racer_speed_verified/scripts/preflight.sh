#!/usr/bin/env bash
# 주행 전 점검만 실행. 예) bash scripts/preflight.sh --kill-foreign
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/setup.bash"
cd "$(dirname "$0")/.."
exec python3 tools/preflight.py "$@"
