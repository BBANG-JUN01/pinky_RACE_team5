"""정지 상태 AMCL 위치 확인: initialpose(path[0]) 발행 -> amcl_pose, 스캔-지도 일치율. 읽기 + /initialpose만 발행."""
import json, math, sys, time
import numpy as np, rclpy, yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
md = sys.argv[1]; dur = float(sys.argv[2]); send_init = sys.argv[3] == '1'
m = yaml.safe_load(open(md + '/map.yaml'))
with open(md + '/' + m['image'], 'rb') as f:
    f.readline(); l = f.readline()
    while l.startswith(b'#'): l = f.readline()
    w, h = map(int, l.split()); f.readline(); img = np.frombuffer(f.read(), np.uint8).reshape(h, w)[::-1]
occ = img < 100; res = m['resolution']; org = m['origin']
near = occ.copy()
for dy in (-2,-1,0,1,2):
    for dx in (-2,-1,0,1,2): near |= np.roll(np.roll(occ, dy, 0), dx, 1)   # 4 cm 이내
p0 = list(json.load(open(md + '/path.json'))['points'][int(sys.argv[4]) if len(sys.argv) > 4 else 0])
if len(sys.argv) > 5: p0[2] = math.radians(float(sys.argv[5]))
if len(sys.argv) > 7: p0[0], p0[1] = float(sys.argv[6]), float(sys.argv[7])
from std_srvs.srv import Empty
rclpy.init(); n = Node('team5_loccheck')
tf = Buffer(); TransformListener(tf, n)
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
st = {}
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda msg: st.__setitem__('amcl', msg),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(LaserScan, '/scan', lambda msg: st.__setitem__('scan', msg), qos_profile_sensor_data)
t0 = time.time(); sent = False; nxt = 2
nm = n.create_client(Empty, '/request_nomotion_update'); nmt = 0
while time.time() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.05)
    if send_init and not sent and pub.get_subscription_count() > 0 and time.time() - t0 > 1:
        msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'; msg.header.stamp = n.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = p0[0], p0[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(p0[2]/2), math.cos(p0[2]/2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01; msg.pose.covariance[35] = 0.03
        pub.publish(msg); sent = True; print(f'initialpose -> ({p0[0]:.2f},{p0[1]:.2f},{math.degrees(p0[2]):.0f}deg)', flush=True)
    if sent and time.time() - nmt > 0.5 and nm.service_is_ready():
        nm.call_async(Empty.Request()); nmt = time.time()
    if time.time() - t0 > nxt and 'scan' in st:
        nxt += 2
        try: t = tf.lookup_transform('map', st['scan'].header.frame_id, Time())
        except Exception as e: print('tf', str(e)[:60], flush=True); continue
        q = t.transform.rotation; yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        s = st['scan']; r = np.array(s.ranges); a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > 0.12) & (r < 2.5)
        X = t.transform.translation.x + r[ok]*np.cos(a[ok]+yaw); Y = t.transform.translation.y + r[ok]*np.sin(a[ok]+yaw)
        I = ((Y-org[1])/res).astype(int); J = ((X-org[0])/res).astype(int)
        ins = (I>=0)&(I<h)&(J>=0)&(J<w); hit = np.zeros(len(I), bool); hit[ins] = near[I[ins], J[ins]]
        b = tf.lookup_transform('map', 'base_footprint', Time()).transform
        by = math.atan2(2*(b.rotation.w*b.rotation.z), 1 - 2*b.rotation.z**2)
        cov = st['amcl'].pose.covariance if 'amcl' in st else None
        sd = f'sd x{math.sqrt(cov[0])*100:.1f} y{math.sqrt(cov[7])*100:.1f} cm yaw{math.degrees(math.sqrt(cov[35])):.1f}deg' if cov is not None else 'no amcl_pose'
        print(f'{time.time()-t0:4.0f}s base ({b.translation.x:.3f},{b.translation.y:.3f},{math.degrees(by):.1f}deg) '
              f'scan match {hit.mean()*100:.0f}% of {ok.sum()} pts, {sd}', flush=True)
