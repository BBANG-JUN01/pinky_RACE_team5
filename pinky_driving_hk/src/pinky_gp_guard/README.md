# pinky_gp_guard 코드 안내

현재는 오프라인 가이드 구현. 실물 연결은 [ROS 연결 절차](../../docs/08_ROS_ADAPTER_GUIDE.md)를 따른다.

## guard.command_guard

D/S01. 제어권·신선도·정지 사유를 통과한 후보만 반환하는 순수 로직.
출력은 (linear m/s, angular rad/s, reason). 실제 base 토픽 발행은 미연결.
하드웨어 adapter에서 이 함수 결과만 발행하고 base 자체 watchdog도 검증한다.

핵심 API: `Velocity, CommandGuard`

```bash
python3 scripts/run_module.py guard.command_guard --demo
```

## guard.robot_health

D/S00-S01. 각 입력의 수신 시각을 같은 로컬 monotonic clock으로 관리.
ROS 연결: scan/odom/vision/중앙 heartbeat callback에서 touch(), timer에서 faults().
촬영 stamp의 시간 동기화/역행/중복 검사는 callback의 별도 책임이다.

핵심 API: `HealthMonitor`

```bash
python3 scripts/run_module.py guard.robot_health --demo
```


## guard.guard_node (S01 실물 노드)

로봇에서 실행한다. 이 노드만 `/cmd_vel`(Twist, pinky_bringup 입력)에 publish한다.

| 방향 | 토픽/서비스 | 형식 | 비고 |
|---|---|---|---|
| 입력 | `/<robot_id>/gp/cmd_vel/{nav,recon,grid}` | Twist | phase에 맞는 출처만 통과 (RACING → nav) |
| 입력 | `/scan`, `/odom` | LaserScan, Odometry | timeout 1.0 s (guard_robot_x.yaml) / 0.3 s |
| 입력 | `/<robot_id>/gp/heartbeat` | std_msgs/Header | PC 생존 신호, timeout 1.0 s (guard_robot_x.yaml) |
| 입력 | `/<robot_id>/gp/estop` | std_msgs/Bool | True면 latch |
| 출력 | `/cmd_vel` | Twist | 30 Hz 고정 발행, 정지 중 0 |
| 출력 | `/<robot_id>/gp/stop_state` | StopState | 활성 정지 사유 전체 |
| 서비스 | `/<robot_id>/gp/enable` | SetBool | fault·E-stop 없을 때만 True 허용 |
| 서비스 | `/<robot_id>/gp/release_estop` | Trigger | E-stop 입력 False 후에만. enable은 따로 |

- 시작은 DISABLED. 센서/heartbeat timeout은 enable을 자동 해제하고, 복구돼도 다시 enable해야 한다.
- 명령 timeout(0.25 s)은 정지만 하고 enable은 유지한다.
- 한계: pinky_bringup에 base watchdog이 없어 guard 프로세스가 비정상 종료하면 마지막 값이 유지된다.

```bash
ros2 launch pinky_gp_guard guard.launch.py
ros2 service call /robot_a/gp/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub /robot_a/gp/estop std_msgs/msg/Bool "{data: true}" --once
```
