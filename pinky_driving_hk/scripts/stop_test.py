#!/usr/bin/env python3
"""S01-04 정지 거리 측정 (로봇에서 실행). guard(RACING, max_linear 상향)가 떠 있고 PC heartbeat가 와야 한다.

  python3 stop_test.py --speeds 0.10 0.15 0.18 --modes zero estop --run 0.6

각 시행: guard enable → nav 입력으로 직진(odom yaw 유지 P제어) → run m 후 정지 트리거
  zero : nav 명령 0 (정상 정지)      estop: /robot_a/gp/estop True (guard latch) → 해제 후 재-enable
트리거 시점 위치·속도 → 정지(|v|<0.005, 0.3 s) 위치까지 진행방향 거리/시간 기록 → 제자리 180° 회전, 전진 복귀, 다시 180° (guard는 후진 금지).
안전: 몸체 폭 전방 0.35 m 이내 장애물 / guard 정지 사유 / 진행 오차 0.15 m 이상이면 즉시 중단·disable.
결과: ~/team5_stop_test.json
"""
import argparse, json, math, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from pinky_gp_interfaces.msg import StopState

ap = argparse.ArgumentParser()
ap.add_argument('--speeds', type=float, nargs='+', default=[0.10, 0.15, 0.18])
ap.add_argument('--modes', nargs='+', default=['zero', 'estop'])
ap.add_argument('--run', type=float, default=0.6)
ap.add_argument('--front-stop', type=float, default=0.35)
ap.add_argument('--robot', default='robot_a')
ap.add_argument('--no-return', action='store_true')
a = ap.parse_args()
ns = f'/{a.robot}/gp'
rclpy.init(); n = rclpy.create_node('team5_stop_test')
S = {'odom': None, 'front': None, 'stop': []}
n.create_subscription(Odometry, '/odom', lambda m: S.__setitem__('odom', m), 20)
def on_scan(m):   # 라이다 yaw 180°: 로봇 정면 = 라이다 각도 π. 몸체 폭(±0.09 m) 통로 안 가장 가까운 전방 거리
    best = 9.0
    for i, r in enumerate(m.ranges):
        if not (math.isfinite(r) and r > 0.05):
            continue
        ang = m.angle_min + i * m.angle_increment - math.pi
        x, y = r * math.cos(ang), r * math.sin(ang)
        if x > 0 and abs(y) < 0.09:
            best = min(best, x)
    S['front'] = best
n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
n.create_subscription(StopState, f'{ns}/stop_state', lambda m: S.__setitem__('stop', list(m.active_reasons)), 10)
cmd = n.create_publisher(Twist, f'{ns}/cmd_vel/nav', 10)
estop = n.create_publisher(Bool, f'{ns}/estop', 10)
en = n.create_client(SetBool, f'{ns}/enable'); rel = n.create_client(Trigger, f'{ns}/release_estop')


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def call(cli, req):
    assert cli.wait_for_service(timeout_sec=5), cli.srv_name
    f = cli.call_async(req); end = time.monotonic() + 5
    while not f.done() and time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
    return f.result()


def pose():
    o = S['odom'].pose.pose; q = o.orientation
    return o.position.x, o.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def vel():
    return S['odom'].twist.twist.linear.x


def send(v, w=0.0):
    t = Twist(); t.linear.x = float(v); t.angular.z = float(w); cmd.publish(t)


def enable(v):
    r = call(en, SetBool.Request(data=v)); print(f'  enable({v}) -> {r.success} {r.message}', flush=True); return r.success


def drive_to(x0, y0, th0, target, v, check_front=True):
    """진행방향 투영 거리 target 까지 v로 주행 (yaw 유지). 반환: 'ok' 또는 중단 사유."""
    while True:
        spin(1 / 30)
        x, y, th = pose(); s = (x - x0) * math.cos(th0) + (y - y0) * math.sin(th0)
        lat = -(x - x0) * math.sin(th0) + (y - y0) * math.cos(th0)
        if check_front and v > 0 and S['front'] is not None and S['front'] < a.front_stop:
            return f'front {S["front"]:.2f} m'
        if any(r for r in S['stop'] if r not in ('NO_CONTROL_AUTHORITY',)) and time.monotonic() - t_en > 0.5:
            return f'guard {S["stop"]}'
        if abs(lat) > 0.15:
            return f'lateral {lat:.2f} m'
        if (v > 0 and s >= target) or (v < 0 and s <= target):
            return 'ok'
        dth = math.atan2(math.sin(th0 - th), math.cos(th0 - th))
        send(v, max(-0.5, min(0.5, 2.0 * dth - 3.0 * lat * (1 if v > 0 else -1))))


def rotate_to(yaw, w=0.6, tol=math.radians(3)):
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        spin(1 / 30); _, _, th = pose(); e = math.atan2(math.sin(yaw - th), math.cos(yaw - th))
        if abs(e) < tol:
            break
        send(0.0, math.copysign(max(0.25, min(w, 1.5 * abs(e))), e))
    return wait_still()


def drive_back(x0, y0, th0, v=0.06):
    """th0+π 방향으로 전진해 출발점(진행방향 s=0)까지. 반환 'ok' 또는 사유."""
    rotate_to(th0 + math.pi)
    xb, yb, _ = pose(); sb = (xb - x0) * math.cos(th0) + (yb - y0) * math.sin(th0)
    r = drive_to(xb, yb, th0 + math.pi, sb, v)
    wait_still(); rotate_to(th0); return r


def wait_still(timeout=5.0):
    t0 = time.monotonic(); still = None
    while time.monotonic() - t0 < timeout:
        send(0.0); spin(1 / 30)
        if abs(vel()) < 0.005:
            still = still or time.monotonic()
            if time.monotonic() - still > 0.3:
                return still - t0
        else:
            still = None
    return None


spin(2.0)
assert S['odom'] is not None and S['front'] is not None, 'odom/scan 없음'
print(f'front {S["front"]:.2f} m, guard {S["stop"]}', flush=True)
results = []
try:
    for v in a.speeds:
        for mode in a.modes:
            x0, y0, th0 = pose()
            print(f'== v={v} mode={mode} start ({x0:.3f},{y0:.3f}) front {S["front"]:.2f}', flush=True)
            if S['front'] < a.run + 0.5:
                print(f'  공간 부족 (front {S["front"]:.2f} m < {a.run + 0.5}) -> 중단', flush=True); raise SystemExit(2)
            if not enable(True):
                raise SystemExit(3)
            t_en = time.monotonic()
            r = drive_to(x0, y0, th0, a.run, v)
            xt, yt, tht = pose(); vt = vel(); tt = time.monotonic()
            if mode == 'estop':
                for _ in range(3):
                    estop.publish(Bool(data=True)); spin(0.01)
            t_stop = wait_still()
            xs, ys, _ = pose()
            d = (xs - xt) * math.cos(th0) + (ys - yt) * math.sin(th0)
            res = {'v_cmd': v, 'mode': mode, 'v_at_trigger': round(vt, 4), 'stop_dist_m': round(d, 4),
                   'stop_time_s': None if t_stop is None else round(t_stop, 3),
                   'trigger_s_m': round((xt - x0) * math.cos(th0) + (yt - y0) * math.sin(th0), 3), 'run_result': r}
            print('  ', json.dumps(res), flush=True); results.append(res)
            if mode == 'estop':
                for _ in range(3):
                    estop.publish(Bool(data=False)); spin(0.05)
                print('  release ->', call(rel, Trigger.Request()).message, flush=True)
            if r != 'ok':
                print('  중단 사유:', r, flush=True); raise SystemExit(4)
            if not a.no_return:
                if mode == 'estop' and not enable(True):
                    raise SystemExit(5)
                t_en = time.monotonic()
                rr = drive_back(x0, y0, th0)
                print(f'  return {rr}', flush=True)
            enable(False); spin(1.0)
finally:
    for _ in range(10):
        send(0.0); spin(0.02)
    try:
        enable(False)
    except Exception as e:
        print('disable 실패', e)
    json.dump(results, open('/home/pinky/team5_stop_test.json', 'w'), indent=1)
    print('SAVED', len(results), flush=True)
