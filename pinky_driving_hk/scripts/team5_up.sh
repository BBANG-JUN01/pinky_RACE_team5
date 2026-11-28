#!/bin/bash
# 로봇 1대 + 노트북 1대로 경기 준비를 한 번에 (팀 결정 2026-11-27: 각자 로봇, 각자 노트북).
#
#   scripts/team5_up.sh                 # robot_a (192.168.204.40, domain 17)
#   ROBOT=robot_b scripts/team5_up.sh   # robot_b (192.168.204.83, domain 13) — B 담당 노트북에서
#   scripts/go.sh                       # 출발 버튼 (guard 는 미리 켜져 있어 바로 출발)
#   scripts/team5_down.sh               # 전부 끄기 (로봇 정지 포함)
#
# 하는 일 (로봇이 움직이는 건 마지막 go.sh 뿐):
#   1. 로봇: bringup, guard, 카메라, nav, LED 서버, LCD/LED 노드 (이미 떠 있으면 그대로 둠)
#   2. 노트북: heartbeat, 비전(깃발 + 브리지, 사람 인식 제외)
#   3. 출발선 위치 잡기 (스캔 일치 MIN_MATCH% 미만이면 중단 → 로봇을 출발선에 다시 놓고 재실행)
#   4. 로봇: lap_follower(체커까지 계속 주행) + race_brain(전략·DRS) 새로 시작 → READY
#   5. 깃발·경기 이벤트 초기화, 심판을 '출발 버튼 대기'로 띄움
# DRS: 각 로봇 race_brain 이 자기 라이다로 앞차를 보고 DRS 검출선에서 앞차 ≤ drs_gap(1.0 m)이면 DRS 구간에서
#      +0.10 m/s (0.15 → 0.25). 노트북끼리 통신은 필요 없음. 노랑·빨강 깃발 중엔 꺼짐. LED 는 DRS 가 켜진 동안 초록.
#
# 바꿀 수 있는 값 (환경 변수): ROBOT IP DOM LABEL MAP START_POSE START_LANE GUARD_YAML STRAT LED MIN_MATCH
set -u
R=$(cd "$(dirname "$0")/.." && pwd)
ROBOT=${ROBOT:-robot_a}
case $ROBOT in
  robot_a) D_IP=192.168.204.40; D_DOM=17; D_LABEL=A ;;
  robot_b) D_IP=192.168.204.83; D_DOM=13; D_LABEL=B ;;
  *) echo "ROBOT 은 robot_a 또는 robot_b"; exit 1 ;;
esac
IP=${IP:-$D_IP}; DOM=${DOM:-$D_DOM}; LABEL=${LABEL:-$D_LABEL}
RW=/home/pinky/team5_ws
MAP=${MAP:-$RW/data/maps/track_wide_20261126_v1_sbs}
START_POSE=${START_POSE:-"0 -3 -0.03 0.126"}          # path 번호, yaw[deg], x, y (출발선)
GUARD_YAML=${GUARD_YAML:-$RW/config/guard_${ROBOT}_fast.yaml}
SHARE=$RW/install/pinky_gp_navigation/share/pinky_gp_navigation/config
STRAT=${STRAT:-$SHARE/brain/strategy_${ROBOT}.yaml}
NAV_PARAMS=${NAV_PARAMS:-$SHARE/nav2_race_fast.yaml}
LED=${LED:-identity}
MIN_MATCH=${MIN_MATCH:-90}
# 출발 차선: 기본은 전략 파일 값 (A=atk 바깥 라인, B=def 안쪽 라인, 나란히 그리드).
#   START_LANE=main 으로 주면 경로 가운데로 출발 (혼자 시험 등).
#   (11-28: atk 로 출발할 때 로봇이 출발선에서 왼쪽으로 치우쳐 놓이면 벽에 붙어 "collision ahead" 로 실패한 적 있음 → 출발선 가운데에 정확히 놓기)
START_LANE=${START_LANE:-}
GO_FILE=${GO_FILE:-/tmp/team5_go}
LOG=$R/logs/race_$(date +%m%d_%H%M%S)_$ROBOT; mkdir -p "$LOG"
SSH="ssh -o BatchMode=yes -o ConnectTimeout=25 pinky@$IP"
step() { echo; echo "== $*"; }
die() { echo "!! $*"; echo "   (로그: $LOG)"; exit 1; }
remote() { timeout "${2:-120}" $SSH "bash -s" <<< "source /opt/ros/jazzy/setup.bash; source ~/pinky_pro/install/local_setup.bash
source $RW/install/local_setup.bash; export ROS_DOMAIN_ID=$DOM
$1"; }

step "1/5 로봇 $ROBOT ($IP, domain $DOM) 연결"
ping -c 2 -W 3 "$IP" > /dev/null || die "로봇 응답 없음 (전원·Wi-Fi 확인)"
remote "echo ok" 40 > /dev/null || die "SSH 실패"

step "    로봇 기본 프로그램"
remote "
up() { pgrep -f \"\$1\" > /dev/null && echo \"  있음: \$2\" || { setsid -f bash -c \"\$3\" > ~/team5_\$2.log 2>&1 < /dev/null; echo \"  시작: \$2\"; started=1; }; }
started=0
up '[b]ringup_robot.launch' bringup 'ros2 launch pinky_bringup bringup_robot.launch.xml'
sleep \$((started * 6))
up '[g]uard.launch.py' guard 'ros2 launch pinky_gp_guard guard.launch.py robot_id:=$ROBOT params:=$GUARD_YAML'
up '[p]inky_cam_pub.py' cam 'python3 ~/pinky_cam_pub.py --ros-args -p fps:=10.0 -p quality:=70 -p red_gain:=1.43 -p blue_gain:=1.20'
up '[r]ace_nav.launch.py' nav 'ros2 launch pinky_gp_navigation race_nav.launch.py robot_id:=$ROBOT map_dir:=$MAP params:=$NAV_PARAMS run_follower:=false'
up '[l]ed_server' led 'ros2 run pinky_led led_server'
sleep 4
up '[l]cd_bridge.py' lcd 'python3 $RW/lcd_integration/lcd_bridge.py --ros-args -p robot_id:=$ROBOT -p label:=$LABEL -p led_backend:=$LED'
for i in \$(seq 1 40); do grep -q 'Managed nodes are active' ~/team5_nav.log && break; sleep 2; done
grep -q 'Managed nodes are active' ~/team5_nav.log && echo '  nav 준비됨' || echo '  NAV_NOT_READY'
echo \"  배터리 \$(timeout 6 ros2 topic echo --once /battery/voltage --field data 2>/dev/null | head -1) V\"
" 200 | tee "$LOG/robot_up.txt"
grep -q NAV_NOT_READY "$LOG/robot_up.txt" && die "nav 가 준비되지 않음 (로봇 ~/team5_nav.log 확인)"

step "2/5 노트북: heartbeat + 비전"
set +u   # ROS setup.bash 는 정의 안 된 변수를 씀
source /opt/ros/jazzy/setup.bash; [ -f "$R/../../install/setup.bash" ] && source "$R/../../install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTRTPS_DEFAULT_PROFILES_FILE=$R/src/pinky_gp_bringup/config/fastdds_peers_${ROBOT}.xml   # 내 로봇만
if pgrep -f "[r]os2 topic pub -r 10 /$ROBOT/gp/heartbeat" > /dev/null; then echo "  있음: heartbeat"; else
  setsid nohup ros2 topic pub -r 10 /$ROBOT/gp/heartbeat std_msgs/msg/Header "{frame_id: pc}" > "$LOG/heartbeat.log" 2>&1 < /dev/null &
  echo "  시작: heartbeat"; fi
VNODES=$(ps -eo args | grep -cE '^python3? .*vision_integration/(floor_filter.py flag|vision_bridge.py)')
if pgrep -f "[r]un_vision.sh $ROBOT" > /dev/null && [ "$VNODES" -ge 2 ]; then echo "  있음: 비전"; else
  for p in $(pgrep -f "[r]un_vision.sh $ROBOT"); do kill -TERM $p; done   # 노드가 죽은 채 남은 스크립트 정리
  sleep 1
  FLAG_SAVE_DIR=$LOG/flags; mkdir -p "$FLAG_SAVE_DIR"
  FLAG_SAVE_DIR=$FLAG_SAVE_DIR setsid nohup bash "$R/vision_integration/run_vision.sh" $ROBOT > "$LOG/vision.log" 2>&1 < /dev/null &
  echo "  시작: 비전 (깃발 화면 저장 $LOG/flags)"
  sleep 15; [ "$(ps -eo args | grep -cE '^python3? .*vision_integration/(floor_filter.py flag|vision_bridge.py)')" -ge 2 ] || die "비전 노드 시작 실패 ($LOG/vision.log)"; fi

step "3/5 출발선 위치 잡기"
LOC=$(remote "cd $RW; timeout 40 python3 loccheck2.py $MAP 12 1 $START_POSE 2>&1 | tail -1" 90)
echo "  $LOC"
M=$(grep -oE 'match [0-9]+%' <<< "$LOC" | grep -oE '[0-9]+')
[ -n "$M" ] && [ "$M" -ge "$MIN_MATCH" ] || die "스캔 일치 ${M:-?}% < $MIN_MATCH% → 로봇을 출발선에 다시 놓고 재실행"

step "4/5 주행 노드 (follower + brain)"
remote "
pkill -INT -f '[r]ace_brain_node --ros-args'; pkill -INT -f '[l]ap_follower_node --ros-args'; sleep 3
setsid -f ros2 run pinky_gp_navigation lap_follower_node --ros-args -p robot_id:=$ROBOT -p path_file:=$MAP/path.json -p laps:=99 \
  -p publish_initial_pose:=false -p auto_start:=false -p finish_index:=2 -p runoff_m:=1.2 -p status_period:=0.2 > ~/team5_follower.log 2>&1 < /dev/null
sleep 5
setsid -f ros2 run pinky_gp_navigation race_brain_node --ros-args --params-file $STRAT -p robot_id:=$ROBOT -p path_file:=$MAP/path.json \
  -p laps_target:=99 ${START_LANE:+-p start_lane:=$START_LANE} > ~/team5_brain.log 2>&1 < /dev/null
for i in \$(seq 1 20); do grep -qE 'READY\]|REFUSED' ~/team5_follower.log && break; sleep 1; done
grep -E 'READY\]|REFUSED' ~/team5_follower.log | sed -E 's/.*\]: //' | tail -1 | cut -c1-90
" 120 | tee "$LOG/nodes.txt"
grep -q 'READY\]' "$LOG/nodes.txt" || die "follower READY 아님"

step "5/5 깃발·이벤트 초기화, 심판 대기"
timeout 10 ros2 topic pub -t 3 -r 3 /vision/flag_reset std_msgs/msg/Empty {} > /dev/null 2>&1
timeout 10 ros2 topic pub -t 3 -r 3 /$ROBOT/gp/race_event_reset std_msgs/msg/Empty {} > /dev/null 2>&1
pgrep -f "[r]ace_referee.py --only $ROBOT" > /dev/null && die "심판이 이미 떠 있음 (team5_down.sh 후 재실행)"
setsid nohup python3 "$R/scripts/race_referee.py" --only $ROBOT --domains $ROBOT=$DOM --go-file "$GO_FILE" --timeout 1800 \
  > "$LOG/referee.log" 2>&1 < /dev/null &
for i in $(seq 1 60); do grep -qE "버튼 대기|Error|실패|Traceback" "$LOG/referee.log" && break; sleep 2; done
cat "$LOG/referee.log"
grep -q "버튼 대기" "$LOG/referee.log" || die "심판 준비 실패"
echo
echo "준비 완료: 'scripts/go.sh' 를 실행하면 바로 출발 (체커 깃발 → 다음 결승선에서 종료)"
echo "진행 보기: tail -f $LOG/referee.log    전부 끄기: scripts/team5_down.sh"
echo "$LOG" > /tmp/team5_last_log_$ROBOT
