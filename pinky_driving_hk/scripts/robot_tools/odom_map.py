"""bag의 /odom 자세 + /scan 으로 occupancy grid를 직접 만든다 (scan matching 없음).
라이다는 base_footprint 기준 (-0.017, 0, 0.125), yaw 180° (S00 TF 실측)."""
import sys, math, numpy as np, yaml
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
bag, out = sys.argv[1], sys.argv[2]
RES, MAXR, LX, LYAW = 0.02, 2.0, -0.017, math.pi
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom', '/scan']))
odom_t, odom_p, scans = [], [], []
while r.has_next():
    topic, d, t = r.read_next()
    if topic == '/odom':
        m = deserialize_message(d, Odometry); q = m.pose.pose.orientation
        odom_t.append(m.header.stamp.sec + m.header.stamp.nanosec*1e-9)
        odom_p.append((m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    else:
        m = deserialize_message(d, LaserScan); scans.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, m))
odom_t = np.array(odom_t); odom_p = np.array(odom_p); odom_p[:, 2] = np.unwrap(odom_p[:, 2])
pts_hit, pts_ray = [], []
for ts, m in scans[::2]:
    if ts < odom_t[0] or ts > odom_t[-1]: continue
    x, y, th = (np.interp(ts, odom_t, odom_p[:, i]) for i in range(3))
    rr = np.asarray(m.ranges); a = m.angle_min + np.arange(rr.size)*m.angle_increment + LYAW
    ok = np.isfinite(rr) & (rr > 0.05) & (rr < MAXR)
    lx, ly = x + LX*math.cos(th), y + LX*math.sin(th)
    ga = th + a[ok]; hx, hy = lx + rr[ok]*np.cos(ga), ly + rr[ok]*np.sin(ga)
    pts_hit.append(np.c_[hx, hy]); pts_ray.append((lx, ly, hx, hy))
H = np.vstack(pts_hit); mn = H.min(0) - 0.2; mx = H.max(0) + 0.2
W, Hh = np.ceil((mx - mn)/RES).astype(int)
hit = np.zeros((Hh, W)); free = np.zeros((Hh, W))
for lx, ly, hx, hy in pts_ray:
    for f in np.linspace(0, 0.97, 40):
        cx = ((lx + f*(hx-lx) - mn[0])/RES).astype(int); cy = ((ly + f*(hy-ly) - mn[1])/RES).astype(int)
        np.add.at(free, (cy, cx), 1)
    np.add.at(hit, (((hy-mn[1])/RES).astype(int), ((hx-mn[0])/RES).astype(int)), 1)
occ = hit >= np.maximum(2, 0.25*free); fr = (free >= 2) & ~occ
img = np.full((Hh, W), 205, np.uint8); img[fr] = 254; img[occ] = 0
Image.fromarray(img[::-1]).save(out + '.pgm')
yaml.safe_dump({'image': out.split('/')[-1] + '.pgm', 'mode': 'trinary', 'resolution': RES, 'origin': [float(mn[0]), float(mn[1]), 0.0],
                'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, open(out + '.yaml', 'w'), sort_keys=False)
print('scans used', len(pts_ray), 'size %dx%d (%.2fx%.2f m)' % (W, Hh, W*RES, Hh*RES), 'occ', int(occ.sum()), 'free', int(fr.sum()))
