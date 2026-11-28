#!/usr/bin/env python3
"""go.sh / stop.sh 가 쓰는 빠른 ROS 도우미 (rclpy 하나로 끝냄, ros2 CLI보다 몇 초 빠름).

  sensors  [--timeout 12]   /scan, /odom 둘 다 들어오면 0
  ready    [--timeout 40]   레이서 준비(loop/run 서비스 + loop/status 수신)면 0
  armed                     지금 출발 상태면 출력 'armed', 아니면 'disarmed' (종료코드 0/1)
  arm                       출발 토큰을 쓰고 loop/run true  (이 키트만 출발시킬 수 있음)
  disarm                    정지 토큰을 쓰고 loop/run false (안 되면 /cmd_vel 0 을 보냄)
  go       [--timeout 8]    센서 확인 + 레이서 준비 확인 + 정지 상태 확인 후 arm (한 번에, go.sh 빠른 길)
  graph                     loop/run 을 부를 수 있는 노드, race/limit·cmd_vel 발행 노드 목록
"""
import argparse, json, os, sys, time

RUN = os.environ.get('PINKY_FIELD_RUN') or os.path.expanduser('~/.pinky_field')
ARM_TOKEN = os.path.join(RUN, 'arm_token')
RESET_TOPICS = ('vision/flag_reset', 'race/solo_reset')
STOP_TOKEN = os.path.join(RUN, 'stop_token')


def write_token(path, why):
    os.makedirs(RUN, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump({'t': time.time(), 'pid': os.getppid(), 'why': why}, f)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=('sensors', 'ready', 'armed', 'arm', 'disarm', 'go', 'graph'))
    ap.add_argument('--timeout', type=float, default=None)
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String, Bool
    from std_srvs.srv import SetBool

    rclpy.init()
    n = Node('pinky_field_quick')
    best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    got = {}

    def spin_until(cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
            if cond():
                return True
        return False

    def reset_pubs():
        # 어제 race_arm.sh 와 같음: PC 깃발 감지(빨강 고정)와 race_solo 경기 상태(빨강 고정·랩)를 출발 직전에 초기화
        from std_msgs.msg import Empty
        return [n.create_publisher(Empty, t, 10) for t in RESET_TOPICS]

    def send_resets(pubs, wait):
        from std_msgs.msg import Empty
        spin_until(lambda: all(p.get_subscription_count() for p in pubs), wait)
        for _ in range(3):
            for p in pubs:
                p.publish(Empty())
            rclpy.spin_once(n, timeout_sec=0.02)
        return [t for t, p in zip(RESET_TOPICS, pubs) if not p.get_subscription_count()]

    def call_run(value, timeout):
        cli = n.create_client(SetBool, 'loop/run')
        if not cli.wait_for_service(timeout_sec=timeout):
            return None, 'loop/run 서비스 없음 (레이서 꺼짐?)'
        fut = cli.call_async(SetBool.Request(data=value))
        if not spin_until(fut.done, timeout):
            return None, 'loop/run 응답 없음'
        r = fut.result()
        return bool(r.success), r.message

    rc = 0
    try:
        if a.cmd == 'sensors':
            from sensor_msgs.msg import LaserScan
            from nav_msgs.msg import Odometry
            n.create_subscription(LaserScan, 'scan', lambda m: got.__setitem__('scan', 1), best)
            n.create_subscription(Odometry, 'odom', lambda m: got.__setitem__('odom', 1), best)
            ok = spin_until(lambda: len(got) == 2, a.timeout or 12)
            print('ok' if ok else 'missing: ' + ','.join(sorted({'scan', 'odom'} - set(got))))
            rc = 0 if ok else 1
        elif a.cmd == 'ready':
            n.create_subscription(String, 'loop/status', lambda m: got.__setitem__('status', m.data), 1)
            cli = n.create_client(SetBool, 'loop/run')
            ok = spin_until(lambda: 'status' in got and cli.service_is_ready(), a.timeout or 40)
            reason = json.loads(got['status']).get('reason') if 'status' in got else None
            print(f'ready ({reason})' if ok else f'not ready (status={reason}, service={cli.service_is_ready()})')
            rc = 0 if ok else 1
        elif a.cmd == 'armed':
            n.create_subscription(Bool, 'loop/armed', lambda m: got.__setitem__('armed', m.data), latch)
            spin_until(lambda: 'armed' in got, a.timeout or 3)
            print('armed' if got.get('armed') else 'disarmed')
            rc = 0 if got.get('armed') else 1
        elif a.cmd == 'arm':
            send_resets(reset_pubs(), 2.0)
            write_token(ARM_TOKEN, 'go.sh')
            ok, msg = call_run(True, a.timeout or 5)
            print(f'arm: {ok} {msg}')
            rc = 0 if ok else 1
        elif a.cmd == 'disarm':
            write_token(STOP_TOKEN, 'stop.sh')
            ok, msg = call_run(False, a.timeout or 2)
            print(f'disarm: {ok} {msg}')
            if not ok:   # 레이서가 없거나 응답이 없으면 모터에 0을 직접 보냄
                from geometry_msgs.msg import Twist
                pub = n.create_publisher(Twist, 'cmd_vel', 1)
                for _ in range(10):
                    pub.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.05)
                print('cmd_vel 0 보냄')
            rc = 0
        elif a.cmd == 'go':
            from sensor_msgs.msg import LaserScan
            from nav_msgs.msg import Odometry
            n.create_subscription(LaserScan, 'scan', lambda m: got.__setitem__('scan', 1), best)
            n.create_subscription(Odometry, 'odom', lambda m: got.__setitem__('odom', 1), best)
            n.create_subscription(String, 'loop/status', lambda m: got.__setitem__('status', m.data), 1)
            n.create_subscription(Bool, 'loop/armed', lambda m: got.__setitem__('armed', m.data), latch)
            cli = n.create_client(SetBool, 'loop/run')
            pubs = reset_pubs()      # 미리 만들어 둬서 아래 대기 동안 연결됨
            need = lambda: {'scan', 'odom', 'status', 'armed'} <= set(got) and cli.service_is_ready()  # noqa: E731
            if not spin_until(need, a.timeout or 8):
                miss = sorted({'scan', 'odom', 'status', 'armed'} - set(got)) + ([] if cli.service_is_ready() else ['loop/run'])
                print('not ready: ' + ','.join(miss)); rc = 2
            elif got['armed']:
                print('already armed'); rc = 0
            else:
                missing = send_resets(pubs, 1.0)
                write_token(ARM_TOKEN, 'go.sh')
                ok, msg = call_run(True, 3)
                note = f' (초기화 못 받은 곳: {",".join(missing)})' if missing else ''
                print(f'arm: {ok} {msg}{note}'); rc = 0 if ok else 1
        elif a.cmd == 'graph':
            spin_until(lambda: False, a.timeout or 2)
            print(json.dumps(graph(n), ensure_ascii=False))
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    sys.exit(rc)


def graph(n):
    """누가 출발/정지를 보낼 수 있나: loop/run 클라이언트, race/limit·cmd_vel·loop/run 서비스 보유 노드."""
    out = {'loop_run_clients': [], 'loop_run_servers': [], 'race_limit_publishers': [], 'cmd_vel_publishers': []}
    for name, ns in n.get_node_names_and_namespaces():
        full = (ns.rstrip('/') + '/' + name) if ns != '/' else '/' + name
        if name == n.get_name():
            continue
        try:
            if any(s == '/loop/run' for s, _ in n.get_client_names_and_types_by_node(name, ns)):
                out['loop_run_clients'].append(full)
            if any(s == '/loop/run' for s, _ in n.get_service_names_and_types_by_node(name, ns)):
                out['loop_run_servers'].append(full)
            pubs = [t for t, _ in n.get_publisher_names_and_types_by_node(name, ns)]
        except Exception:
            continue
        if '/race/limit' in pubs:
            out['race_limit_publishers'].append(full)
        if '/cmd_vel' in pubs:
            out['cmd_vel_publishers'].append(full)
    return out


if __name__ == '__main__':
    main()
