"""S02 축소판: 자동 매핑 주행 노드 (양쪽 벽 중앙 유지). 로봇에서 실행.

출력은 guard의 recon 입력(/robot_a/gp/cmd_vel/recon)으로만 보낸다. 실제 모터는 guard가 결정.
- LaserScan을 base_footprint 기준 각도로 변환 (TF에서 lidar yaw 조회, 실패 시 lidar_yaw 파라미터)
- odom 누적 이동거리가 distance_limit에 도달하거나 timeout이면 정지(DONE)
- scan이 오래되면 0 명령
- dry_run:=true 이면 Twist는 보내지 않고 debug만 발행
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .wall_follower import corridor_command


def sector(angles, ranges, lo, hi, pct, max_range):
    """영역 거리. max_range 안의 점이 부족하고 먼 점(>max_range, inf 포함)이 있으면 '열림'으로 max_range 반환."""
    inside = (angles >= math.radians(lo)) & (angles <= math.radians(hi))
    near = ranges[inside & np.isfinite(ranges)]
    if near.size >= 3:
        return float(np.percentile(near, pct))
    far = np.count_nonzero(inside & (ranges == np.inf))
    return max_range if far >= 3 else None


class ReconDrive(Node):
    def __init__(self):
        super().__init__('gp_recon_drive')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.robot_id = p('robot_id', 'robot_a')
        self.base_frame = p('base_frame', 'base_footprint')
        self.lidar_yaw_fallback = float(p('lidar_yaw', math.pi))
        self.speed = float(p('speed', 0.08))
        self.kp = float(p('kp', 1.5))
        self.stop_distance = float(p('stop_distance', 0.15))
        self.slow_distance = float(p('slow_distance', 0.45))
        self.max_yaw = float(p('max_yaw', 0.8))
        self.half_width = float(p('half_width', 0.20))
        self.max_range = float(p('max_range', 1.5))
        self.distance_limit = float(p('distance_limit', 12.0))
        self.timeout = float(p('timeout', 240.0))
        self.scan_timeout = float(p('scan_timeout', 0.3))
        self.dry_run = bool(p('dry_run', True))
        self.sectors = {  # base 기준 각도(도), 반시계 +
            'front': (-15., 15.), 'left': (30., 80.), 'right': (-80., -30.)}
        self.pct = float(p('percentile', 20.0))
        ns = f'/{self.robot_id}/gp'
        self.cmd_pub = self.create_publisher(Twist, f'{ns}/cmd_vel/recon', 10)
        self.dbg_pub = self.create_publisher(String, f'{ns}/recon/debug', 10)
        self.create_subscription(LaserScan, p('scan_topic', '/scan'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.on_odom, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.lidar_yaw = None
        self.scan = None
        self.scan_at = None
        self.last_xy = None
        self.travelled = 0.
        self.started = time.monotonic()
        self.state = 'RUNNING'
        self.create_timer(1.0 / float(p('rate_hz', 15.0)), self.tick)
        self.get_logger().info(f'recon drive up dry_run={self.dry_run} speed={self.speed} kp={self.kp} '
                               f'limit={self.distance_limit} m timeout={self.timeout} s')

    def on_scan(self, msg):
        if self.lidar_yaw is None:
            try:
                q = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, rclpy.time.Time()).transform.rotation
                self.lidar_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.get_logger().info(f'lidar yaw from TF: {math.degrees(self.lidar_yaw):.1f} deg')
            except Exception as e:  # TF 아직 없음
                self.get_logger().warn(f'TF {self.base_frame}<-{msg.header.frame_id} 없음, 대기 ({e})',
                                       throttle_duration_sec=2.0)
                return
        r = np.asarray(msg.ranges, dtype=float)
        r[r < max(msg.range_min, 0.05)] = np.nan          # 무효(0, 너무 가까움)
        r[r > min(msg.range_max, self.max_range)] = np.inf  # 범위 밖 = 열림
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment + self.lidar_yaw
        a = (a + math.pi) % (2 * math.pi) - math.pi
        self.scan = {k: sector(a, r, lo, hi, self.pct, self.max_range) for k, (lo, hi) in self.sectors.items()}
        self.scan_at = time.monotonic()

    def on_odom(self, msg):
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_xy is not None:
            step = math.dist(xy, self.last_xy)
            if step < 0.2:  # 점프 무시
                self.travelled += step
        self.last_xy = xy

    def tick(self):
        now = time.monotonic()
        if self.state == 'RUNNING':
            if self.travelled >= self.distance_limit:
                self.state = 'DONE_DISTANCE'
                self.get_logger().info(f'DONE: travelled {self.travelled:.2f} m')
            elif now - self.started > self.timeout:
                self.state = 'DONE_TIMEOUT'
                self.get_logger().warn('DONE: timeout')
        if self.state != 'RUNNING':
            lin, yaw, why = 0., 0., self.state
        elif self.scan is None or now - self.scan_at > self.scan_timeout:
            lin, yaw, why = 0., 0., 'SCAN_STALE'
        else:
            s = self.scan
            lin, yaw, why = corridor_command(s['front'], s['left'], s['right'], self.speed, self.kp,
                                             self.stop_distance, self.slow_distance, self.max_yaw, self.half_width)
        if not self.dry_run:
            t = Twist(); t.linear.x, t.angular.z = float(lin), float(yaw)
            self.cmd_pub.publish(t)
        d = {'state': self.state, 'mode': why, 'lin': round(lin, 3), 'yaw': round(yaw, 3),
             'travelled': round(self.travelled, 2), 'dry_run': self.dry_run}
        if self.scan:
            d.update({k: (round(v, 3) if v is not None else None) for k, v in self.scan.items()})
        self.dbg_pub.publish(String(data=json.dumps(d)))


def main(args=None):
    rclpy.init(args=args)
    node = ReconDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if not node.dry_run:
                for _ in range(3):
                    node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
