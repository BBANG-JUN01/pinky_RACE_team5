#!/bin/bash
# 1인 1로봇 레이싱 PC 시뮬: 각 로봇 race_brain(자기 라이다로 상대 인식) + race_referee(출발·감시만).
# 사람 모형: SIM_OBST="x,y,r;..." BRIDGE=1 → 장애물 + 가짜 사람 인식(sim_person.py)
# 사용: SPEC="robot_a:91:8:atk robot_b:92:8:def" FINISH=8 scripts/sim_brain.sh [laps] - [map_dir]  (STRAT_DIR=전략 yaml 폴더)
LAPS=${1:-3}; DRS=${2:-0.15}
R=$(cd "$(dirname "$0")/.." && pwd); MAP=${3:-$R/data/maps/track_a_pass_sim_v1}; S=/tmp/pinky_sim_pass; rm -rf $S; mkdir -p $S
source /opt/ros/jazzy/setup.bash; source $R/../../install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS ROS_DOMAIN_ID
PIDS=()
cleanup(){ for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null; done; sleep 3; for p in "${PIDS[@]}"; do kill -TERM -- -$p 2>/dev/null; kill -TERM $p 2>/dev/null; done; }
trap cleanup EXIT
SPEC=${SPEC:-"robot_a:91:156 robot_b:92:150"}
setsid python3 $R/scripts/sim_world.py $MAP $S $SPEC > $S/world.log 2>&1 & PIDS+=($!)
for spec in $SPEC; do IFS=: read RID DOM IDX LANE <<< "$spec"; export ROS_DOMAIN_ID=$DOM; mkdir -p $S/$RID
  setsid ros2 run pinky_gp_guard guard_node --ros-args --params-file $R/src/pinky_gp_guard/config/guard_$RID.yaml -p max_linear:=${GUARD_LIN:-0.18} -p max_angular:=${GUARD_ANG:-0.8} > $S/$RID/guard.log 2>&1 & PIDS+=($!)
  setsid ros2 topic pub -r 10 /$RID/gp/heartbeat std_msgs/msg/Header "{frame_id: sim}" > /dev/null 2>&1 & PIDS+=($!)
  setsid ros2 launch pinky_gp_navigation race_nav.launch.py robot_id:=$RID map_dir:=$MAP ${NAV_PARAMS:+params:=$NAV_PARAMS} > $S/$RID/nav.log 2>&1 & PIDS+=($!)
done
sleep 15
for spec in $SPEC; do IFS=: read RID DOM IDX LANE <<< "$spec"; export ROS_DOMAIN_ID=$DOM
  setsid ros2 run pinky_gp_navigation lap_follower_node --ros-args -p robot_id:=$RID -p path_file:=$MAP/path.json -p laps:=$LAPS \
    -p publish_initial_pose:=true -p initial_pose_index:=$IDX -p initial_pose_lateral:=$(python3 -c "import json;d=json.load(open('$MAP/path.json'));L=d['lanes'];i=$IDX;print(L['$LANE'][i]-L['main'][i] if '$LANE' else 0.0)") -p auto_start:=false -p status_period:=0.2 -p finish_index:=${FINISH:-0} -p runoff_m:=1.2 > $S/$RID/follower.log 2>&1 & PIDS+=($!)
done
sleep 8; unset ROS_DOMAIN_ID
for spec in $SPEC; do IFS=: read RID DOM IDX LANE <<< "$spec"; export ROS_DOMAIN_ID=$DOM
  setsid ros2 run pinky_gp_navigation race_brain_node --ros-args --params-file ${STRAT_DIR:-$R/src/pinky_gp_navigation/config/brain}/strategy_$RID.yaml -p robot_id:=$RID -p path_file:=$MAP/path.json $(eval echo \${BRAIN_$RID}) > $S/$RID/brain.log 2>&1 & PIDS+=($!)
done
if [ -n "$LCD" ]; then for spec in $SPEC; do IFS=: read RID DOM IDX LANE <<< "$spec"; export ROS_DOMAIN_ID=$DOM
  setsid python3 $R/lcd_integration/lcd_bridge.py --ros-args -p robot_id:=$RID -p lcd_backend:=file -p lcd_file_path:=$S/$RID/lcd.png > $S/$RID/lcd.log 2>&1 & PIDS+=($!)
done; fi
if [ -n "$BRIDGE" ]; then for spec in $SPEC; do IFS=: read RID DOM IDX LANE <<< "$spec"; export ROS_DOMAIN_ID=$DOM
  setsid python3 $R/vision_integration/vision_bridge.py --ros-args -p robot_id:=$RID > $S/$RID/bridge.log 2>&1 & PIDS+=($!)
  [ -n "$SIM_OBST" ] && { setsid python3 $R/vision_integration/sim_person.py > $S/$RID/sim_person.log 2>&1 & PIDS+=($!); }
done; fi
sleep 4; unset ROS_DOMAIN_ID
[ -n "$EVENTS" ] && { setsid python3 $R/vision_integration/fake_events.py --robots robot_a=91,robot_b=92 $EVENTS > $S/events.log 2>&1 & PIDS+=($!); }
timeout $(( LAPS * 200 + 60 )) python3 $R/scripts/race_referee.py --domains robot_a=91,robot_b=92 "${@:4}" 2>&1 | tee $S/coord.log
