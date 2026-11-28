#!/usr/bin/env python3
"""S04/S05 두 로봇 시차 출발 + 간격 감시 (PC에서 실행). 로봇은 각자 도메인에서 guard·nav·lap_follower(auto_start:=false) 실행 중이어야 함.

  FASTRTPS_DEFAULT_PROFILES_FILE=src/pinky_gp_bringup/config/fastdds_peers_both.xml \\
    python3 scripts/pair_start.py --leader robot_a --start-gap 0.30

1. 두 follower가 READY 인지 확인 (nav/status 2 Hz)
2. 앞 로봇 guard enable -> nav/start
3. 두 로봇 사이 빈 간격(중심거리 - 로봇 길이)이 start-gap 이상이 되면 뒤 로봇 guard enable -> nav/start
4. 간격 < estop-gap 이면 뒤 로봇 E-stop (latch). 둘 다 DONE/FAILED 면 종료. Ctrl-C = 두 로봇 guard disable(실패 시 E-stop).
heartbeat는 별도 프로세스 (이 스크립트가 죽어도 로봇은 nav/guard 규칙대로 동작).
"""
import argparse, json, math, time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

DOMAINS = {'robot_a': 17, 'robot_b': 13}
ROBOT_LEN = 0.12


class Robot:
    def __init__(self, rid):
        self.rid = rid; self.st = None; self.t = 0.0
        self.ctx = rclpy.Context(); rclpy.init(context=self.ctx, domain_id=DOMAINS[rid])
        self.node = rclpy.create_node(f'team5_pair_{rid}', context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx); self.ex.add_node(self.node)
        ns = f'/{rid}/gp'
        self.node.create_subscription(String, f'{ns}/nav/status', self.on_status, 10)
        self.enable = self.node.create_client(SetBool, f'{ns}/enable')
        self.start = self.node.create_client(Trigger, f'{ns}/nav/start')
        self.estop_pub = self.node.create_publisher(Bool, f'{ns}/estop', 10)

    def on_status(self, m):
        d = json.loads(m.data)
        if 'x' in d:
            self.st, self.t = d, time.monotonic()

    def spin(self):
        self.ex.spin_once(timeout_sec=0.02)

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{self.rid}: {client.srv_name} not available')
        fut = client.call_async(req); t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            self.spin()
        if not fut.done():
            raise RuntimeError(f'{self.rid}: {client.srv_name} timeout')
        return fut.result()

    def go(self):
        r = self.call(self.enable, SetBool.Request(data=True))
        print(f'{self.rid} enable: {r.success} {r.message}', flush=True)
        if not r.success:
            raise RuntimeError('enable refused')
        r = self.call(self.start, Trigger.Request())
        print(f'{self.rid} start: {r.success} {r.message}', flush=True)
        if not r.success:
            raise RuntimeError('start refused')

    def estop(self):
        for _ in range(5):
            self.estop_pub.publish(Bool(data=True)); self.spin(); time.sleep(0.05)
        print(f'!! ESTOP {self.rid}', flush=True)


def gap(a, b):
    return math.dist((a.st['x'], a.st['y']), (b.st['x'], b.st['y'])) - ROBOT_LEN


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--leader', default='robot_a', choices=list(DOMAINS))
    ap.add_argument('--start-gap', type=float, default=0.30, help='뒤 로봇 출발 조건: 빈 간격 (m)')
    ap.add_argument('--estop-gap', type=float, default=0.05, help='이보다 가까우면 뒤 로봇 E-stop (m)')
    ap.add_argument('--stale', type=float, default=2.0, help='status 이 시간 이상 끊기면 경고 (s)')
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--domains', default='', help='시뮬용: robot_a=91,robot_b=92')
    a = ap.parse_args()
    for kv in filter(None, a.domains.split(',')):
        k, v = kv.split('='); DOMAINS[k] = int(v)
    lead = Robot(a.leader); foll = Robot([r for r in DOMAINS if r != a.leader][0])
    both = (lead, foll)
    t0 = time.monotonic()
    while any(r.st is None or r.st['state'] != 'READY' for r in both):
        for r in both: r.spin()
        if time.monotonic() - t0 > 40:
            raise SystemExit('READY 대기 실패: ' + ', '.join(f'{r.rid}={r.st and r.st["state"]}' for r in both))
    print(f'READY both, gap {gap(lead, foll):.2f} m (leader {lead.rid})', flush=True)
    lead.go()
    started = False; last_print = 0; t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.timeout:
            for r in both: r.spin()
            now = time.monotonic(); g = gap(lead, foll)
            if not started and g >= a.start_gap and lead.st['state'] == 'RUNNING':
                print(f'{now - t0:5.1f}s gap {g:.2f} m >= {a.start_gap} -> start {foll.rid}', flush=True)
                foll.go(); started = True
            if started and g < a.estop_gap and foll.st['state'] in ('RUNNING', 'WAIT_RETRY'):
                foll.estop(); break
            if now - last_print > 1.0:
                last_print = now
                stale = [r.rid for r in both if now - r.t > a.stale]
                print(f'{now - t0:5.1f}s gap {g:.2f} m | ' + ' | '.join(
                    f"{r.rid} {r.st['state']} {r.st['progress']}/{r.st['end']} retry {r.st['retries']}" for r in both)
                    + (f' | STALE {stale}' if stale else ''), flush=True)
            if all(r.st['state'] in ('DONE', 'FAILED', 'REFUSED') for r in both) or \
                    (not started and lead.st['state'] in ('FAILED', 'REFUSED')):
                print('end: ' + ', '.join(f"{r.rid}={r.st['state']}" for r in both), flush=True); break
    except KeyboardInterrupt:
        for r in both:
            try:
                r.call(r.enable, SetBool.Request(data=False), timeout=3.0); print(f'{r.rid} disabled', flush=True)
            except Exception as e:
                print(f'{r.rid} disable 실패 {e} -> E-stop', flush=True); r.estop()


if __name__ == '__main__':
    main()
