import json, math, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
rclpy.init(); n = Node('team5_dumpscan'); tf = Buffer(); TransformListener(tf, n); out = []
def cb(s):
    try: t = tf.lookup_transform('map', s.header.frame_id, Time()).transform
    except Exception: return
    q = t.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    out.append({'x': t.translation.x, 'y': t.translation.y, 'yaw': yaw, 'amin': s.angle_min, 'inc': s.angle_increment,
                'r': [r if math.isfinite(r) else -1 for r in s.ranges]})
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
t0 = time.time()
while time.time()-t0 < 4: rclpy.spin_once(n, timeout_sec=0.05)
json.dump(out[-10:], open('/tmp/team5_scans.json', 'w')); print(len(out))
