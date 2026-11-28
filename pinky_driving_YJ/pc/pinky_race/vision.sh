#!/usr/bin/env bash
# PC 비전 한 줄 켜기 (창 없음, 출발 신호 절대 안 보냄): bash ~/pinky_race/vision.sh
#   끄기: bash ~/pinky_race/vision.sh stop
# 중계 노드(pc_relay)가 로봇 영상·라이다를 BEST_EFFORT 로 한 번만 받고, 깃발 감지 + 상대 핑키 YOLO 가
# 그 중계본(pc/...)을 씀. 사람 감지·출발등 없음. 결과: vision/flag, vision/opponent (도메인 13).

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=13 ROS_LOCALHOST_ONLY=0 RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
V=~/pinky_project_vision/vision; PY=~/pinky_worlds/.venv_yolo/bin/python; L=~/pinky_project_vision/logs; mkdir -p "$L"
say(){ echo "[$(date +%H:%M:%S)] $*"; }
stop_all(){ pkill -f "[p]c_relay.py"; pkill -f "[f]lag_detector.py"; pkill -f "[o]pponent_detect.py"; pkill -f "[s]tart_light_detector.py"; pkill -f "[p]erson_stop.py"; sleep 1; }
if [ "${1:-}" = stop ]; then stop_all; say "비전 끔"; exit 0; fi
if ! ip -4 addr | grep -q 'inet 192\.168\.4\.'; then say "로봇 Wi-Fi(pinky_d39c)에 연결 안 됨"; exit 1; fi
stop_all
cd "$V"
R="-r camera/image_raw/compressed:=pc/camera/image_raw/compressed -r scan:=pc/scan -r /tf:=/pc/tf -r /tf_static:=/pc/tf_static"
setsid nohup python3 pc_relay.py > "$L/relay.log" 2>&1 < /dev/null &
setsid nohup $PY flag_detector.py --ros-args $R -p show:=false -p compressed:=true -p hfov_deg:=55.0 -p flag_w:=0.07 -p flag_h:=0.06 -p checker_sq:=0.015 -p checker_cols:=7 -p checker_rows:=4 -p min_area:=600 -p max_dist:=0.0 -p window:=2 -p need:=1 -p min_height:=0.06 -p max_height:=0.13 -p cam_tilt_deg:=9.0 > "$L/flag.log" 2>&1 < /dev/null &
setsid nohup $PY opponent_detect.py --ros-args $R -p model:=../models/pinky_v2.pt -p hfov_deg:=55.0 -p cam_tilt_deg:=9.0 -p show:=false > "$L/opponent.log" 2>&1 < /dev/null &
sleep 2
say "비전 켬 (relay, flag, opponent). 로그: $L   끄기: bash ~/pinky_race/vision.sh stop"
