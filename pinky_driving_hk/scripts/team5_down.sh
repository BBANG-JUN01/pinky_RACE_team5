#!/bin/bash
# team5_up.sh 로 켠 것을 모두 끈다 (로봇 정지 포함).
#   scripts/team5_down.sh                 # robot_a
#   ROBOT=robot_b scripts/team5_down.sh
#   KEEP_ROBOT=1 scripts/team5_down.sh    # 노트북 쪽만 끄고 로봇 프로그램은 둠 (주행 노드만 정지)
set -u
ROBOT=${ROBOT:-robot_a}
case $ROBOT in robot_a) D_IP=192.168.204.40 ;; robot_b) D_IP=192.168.204.83 ;; *) echo "ROBOT?"; exit 1 ;; esac
IP=${IP:-$D_IP}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=25 pinky@$IP"
pids() { ps -eo pid,args | awk -v p="$1" '$0 ~ p && $0 !~ /awk/ {print $1}'; }

echo "== 심판 (guard 끄기 포함)"
for p in $(pids "race_referee.py --only $ROBOT"); do kill -INT "$p"; done
for i in $(seq 1 15); do [ -z "$(pids "race_referee.py --only $ROBOT")" ] && break; sleep 1; done
for p in $(pids "race_referee.py --only $ROBOT"); do kill -TERM "$p"; done

echo "== 노트북: 비전, heartbeat"
for p in $(pids "run_vision.sh $ROBOT") $(pids "/vision_integration/(floor_filter|vision_bridge|pc_static_tf).py") \
         $(pids "tail -F /tmp/team5_vision_$ROBOT") $(pids "ros2 topic pub -r 10 /$ROBOT/gp/heartbeat"); do
  kill -INT "$p" 2>/dev/null; done
sleep 3

echo "== 로봇 $ROBOT ($IP)"
if [ "${KEEP_ROBOT:-0}" = 1 ]; then PAT='[r]ace_brain_node|[l]ap_follower_node'; else
  PAT='[r]ace_brain_node|[l]ap_follower_node|[l]cd_bridge.py|[p]inky_cam_pub|[r]os2 launch|[l]ed_server'; fi
timeout 90 $SSH "bash -s" <<EOF || echo "!! 로봇 연결 실패 (전원이 꺼졌으면 괜찮음)"
for p in \$(ps -eo pid,args | grep -E '$PAT' | awk '{print \$1}'); do kill -INT \$p 2>/dev/null; done
sleep 8
for p in \$(ps -eo pid,args | grep -E '$PAT|[c]ontroller_server|[a]mcl|[g]uard_node|[s]llidar|[p]inky_bringup|[m]ap_server' | awk '{print \$1}'); do
  [ "${KEEP_ROBOT:-0}" = 1 ] || kill -TERM \$p 2>/dev/null; done
sleep 2
echo "  남은 주행 프로그램: \$(ps -eo args | grep -cE '$PAT')"
EOF
echo "끝"
