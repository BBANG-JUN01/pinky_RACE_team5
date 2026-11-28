"""robot_a 1회 주행: guard enable -> nav/start -> status 감시 -> DONE/FAILED/timeout 시 disable."""
import json, sys, time, rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from pinky_gp_interfaces.msg import StopState
import math
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rid = sys.argv[2] if len(sys.argv) > 2 else 'robot_a'; ns = f'/{rid}/gp'; TO = float(sys.argv[1]) if len(sys.argv) > 1 else 200
rclpy.init(); n = rclpy.create_node('team5_run1'); st = {}; stop = {'r': []}
n.create_subscription(String, f'{ns}/nav/status', lambda m: st.update(json.loads(m.data)), 10)
n.create_subscription(StopState, f'{ns}/stop_state', lambda m: stop.__setitem__('r', list(m.active_reasons)), 10)
trace = open('/home/pinky/team5_lap_trace.csv', 'w'); trace.write('t,x,y,scan_min\n'); sm = {'v': 9.0}
def on_scan(m):
    v = [r for r in m.ranges if math.isfinite(r) and r > 0.08]
    sm['v'] = min(v) if v else 9.0
n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
en = n.create_client(SetBool, f'{ns}/enable'); go = n.create_client(Trigger, f'{ns}/nav/start')
def call(c, r):
    assert c.wait_for_service(timeout_sec=5), c.srv_name
    f = c.call_async(r)
    while not f.done(): rclpy.spin_once(n, timeout_sec=0.05)
    return f.result()
def spin(t):
    e = time.monotonic() + t
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.05)
spin(1.5); print('state', st.get('state'), 'progress', st.get('progress'), 'guard', stop['r'], flush=True)
t0 = time.monotonic(); last = 0; seen = set()
try:
    print('enable', call(en, SetBool.Request(data=True)).message, flush=True)
    print('start', call(go, Trigger.Request()).message, flush=True)
    while time.monotonic() - t0 < TO:
        spin(0.1); t = time.monotonic() - t0
        if st.get('state') == 'RUNNING': trace.write(f"{t:.2f},{st.get('x')},{st.get('y')},{sm['v']:.3f}\n")
        if st.get('msg') not in ('tick', None) and (st.get('msg'), st.get('progress')) not in seen:
            seen.add((st.get('msg'), st.get('progress')))
            if 'send' not in st['msg']: print(f'{t:6.1f}s [{st["state"]}] {st["msg"]} p{st.get("progress")}', flush=True)
        if t - last > 10:
            last = t; print(f'{t:6.1f}s {st.get("state")} p{st.get("progress")}/{st.get("end")} ({st.get("x")},{st.get("y")}) guard {stop["r"]}', flush=True)
        if st.get('state') in ('DONE', 'FAILED', 'REFUSED'): break
finally:
    print('disable', call(en, SetBool.Request(data=False)).message, flush=True)
    print('RESULT', json.dumps({k: st.get(k) for k in ('state', 'progress', 'end', 'laps_done', 'lap_times', 'finish_time', 'retries', 'x', 'y')}), flush=True)
