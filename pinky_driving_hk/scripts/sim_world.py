#!/usr/bin/env python3
"""PC 전용 2대 시뮬레이터 (S09 추월 사전 검증). 한 프로세스에 로봇별 ROS context(도메인)를 따로 둔다.

  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 scripts/sim_world.py <map_dir> <log_dir> robot_a:91:166 robot_b:92:160

- 각 로봇: /cmd_vel 구독 → 차동 구동 적분(30 Hz), /odom + TF odom->base_footprint, 정적 TF 라이다(yaw 180°)
- /scan: 지도 + **다른 로봇 몸체(0.12 x 0.12 사각형)** raycast (10 Hz, 0.5°)
- 시작 자세 = path.json points[idx] (경기선)
- 판정: 로봇-벽 접촉(몸체 모서리·변이 지도 점유 칸), 로봇-로봇 접촉(사각형 겹침, SAT) → CONTACT 로그
- trace: <log_dir>/world_trace.csv (t, 로봇별 x,y,th,v, 로봇 간 빈 간격, 벽 최소 여유)
"""
import json
import os
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from PIL import Image
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LIDAR_X, LIDAR_YAW, HALF = -0.017, math.pi, 0.06
ANG = np.radians(np.arange(-180, 180, 0.5))


def corners(x, y, th, h=HALF):
    c, s = math.cos(th), math.sin(th)
    return np.array([(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((h, h), (-h, h), (-h, -h), (h, -h))])


def rect_overlap(p, q):
    for P in (p, q):
        for i in range(4):
            e = P[(i + 1) % 4] - P[i]; ax = np.array([-e[1], e[0]])
            a, b = p @ ax, q @ ax
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def rect_gap(p, q):
    """두 사각형 최소 거리 근사 (모서리-변 거리, 겹치면 0)."""
    if rect_overlap(p, q):
        return 0.0
    best = 9.0
    for A, B in ((p, q), (q, p)):
        for v in A:
            for i in range(4):
                a, b = B[i], B[(i + 1) % 4]; t = np.clip(np.dot(v - a, b - a) / np.dot(b - a, b - a), 0, 1)
                best = min(best, float(np.linalg.norm(v - (a + t * (b - a)))))
    return best


class Bot:
    def __init__(self, world, rid, dom, start):
        self.w, self.rid = world, rid
        self.ctx = rclpy.Context(); rclpy.init(context=self.ctx, domain_id=dom)
        self.node = rclpy.create_node(f'sim_{rid}', context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx); self.ex.add_node(self.node)
        self.start = np.array(start, float); self.x = self.y = self.th = 0.0
        self.v = self.w_ = 0.0; self.cmd_at = 0.0
        self.odom_pub = self.node.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.node.create_publisher(LaserScan, '/scan', 10)
        self.tfb = TransformBroadcaster(self.node)
        st = TransformStamped(); st.header.frame_id = 'base_footprint'; st.child_frame_id = 'rplidar_link'
        st.transform.translation.x, st.transform.translation.z = LIDAR_X, 0.125
        st.transform.rotation.z, st.transform.rotation.w = math.sin(LIDAR_YAW / 2), math.cos(LIDAR_YAW / 2)
        self.stb = StaticTransformBroadcaster(self.node); self.stb.sendTransform(st)
        self.node.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)

    def on_cmd(self, m):
        self.v, self.w_, self.cmd_at = m.linear.x, m.angular.z, time.monotonic()

    def pose(self):
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        return (self.start[0] + c * self.x - s * self.y, self.start[1] + s * self.x + c * self.y, self.start[2] + self.th)

    def step(self, dt):
        if time.monotonic() - self.cmd_at > 0.5:
            self.v = self.w_ = 0.0
        self.th += self.w_ * dt
        self.x += self.v * math.cos(self.th) * dt; self.y += self.v * math.sin(self.th) * dt
        now = self.node.get_clock().now().to_msg(); qz, qw = math.sin(self.th / 2), math.cos(self.th / 2)
        o = Odometry(); o.header.stamp = now; o.header.frame_id = 'odom'; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w_
        self.odom_pub.publish(o)
        t = TransformStamped(); t.header = o.header; t.child_frame_id = 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tfb.sendTransform(t)

    def scan(self, others):
        mx, my, mth = self.pose()
        lx, ly = mx + LIDAR_X * math.cos(mth), my + LIDAR_X * math.sin(mth)
        a = mth + LIDAR_YAW + ANG
        ranges = self.w.raycast(lx, ly, a)
        dx, dy = np.cos(a), np.sin(a)
        for ob in others:                      # 다른 로봇 몸체: 사각형 slab 교차
            ox, oy, oth = ob.pose(); c, s = math.cos(-oth), math.sin(-oth)
            px, py = c * (lx - ox) - s * (ly - oy), s * (lx - ox) + c * (ly - oy)
            ux, uy = c * dx - s * dy, s * dx + c * dy
            with np.errstate(divide='ignore', invalid='ignore'):
                t1x, t2x = (-HALF - px) / ux, (HALF - px) / ux
                t1y, t2y = (-HALF - py) / uy, (HALF - py) / uy
            tmin = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
            tmax = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
            hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0.05)
            ranges = np.where(hit & (tmin < ranges), tmin, ranges)
        for ox, oy, rr in (self.w.obst if os.environ.get('SIM_OBST_LIDAR', '1') != '0' else []):   # 사람 모형 (SIM_OBST="x,y,r;...", SIM_OBST_LIDAR=0 이면 라이다에 안 보임 = 실물 낮은 모형)
            fx, fy = lx - ox, ly - oy; b = fx * dx + fy * dy; c = fx * fx + fy * fy - rr * rr
            disc = b * b - c
            with np.errstate(invalid='ignore'):
                t = -b - np.sqrt(np.where(disc >= 0, disc, np.nan))
            ok = np.isfinite(t) & (t > 0.05) & (t < ranges)
            ranges = np.where(ok, t, ranges)
        fin = np.isfinite(ranges); ranges[fin] += np.random.normal(0, 0.005, fin.sum())
        m = LaserScan(); m.header.stamp = self.node.get_clock().now().to_msg(); m.header.frame_id = 'rplidar_link'
        m.angle_min, m.angle_max = float(ANG[0]), float(ANG[-1]); m.angle_increment = float(ANG[1] - ANG[0])
        m.scan_time = 0.1; m.range_min, m.range_max = 0.05, 12.0; m.ranges = ranges.astype(float).tolist()
        self.scan_pub.publish(m)


class World:
    def __init__(self, map_dir, log_dir, specs):
        m = yaml.safe_load(open(map_dir / 'map.yaml'))
        img = np.array(Image.open(map_dir / m['image']))[::-1]
        self.occ = img != 254; self.res, self.org = m['resolution'], m['origin'][:2]
        self.clear = ndimage.distance_transform_edt(~self.occ) * self.res
        pj = json.load(open(map_dir / 'path.json')); pts = pj['points']
        self.bots = []
        import os
        self.obst = [tuple(map(float, o.split(','))) for o in os.environ.get('SIM_OBST', '').split(';') if o.strip()]
        self.min_obst = 9.0
        for sp in specs:   # rid:dom:idx[:lane]  lane = path.json lanes 키 (나란히 그리드)
            f = sp.split(':'); rid, dom, idx = f[:3]; k = int(idx) % len(pts); p0 = pts[k]
            if len(f) > 3:
                c = pj['lanes']['center'][k]; o = pj['lanes'][f[3]][k]; p0 = [c[0] - o * math.sin(c[2]), c[1] + o * math.cos(c[2]), c[2]]
            self.bots.append(Bot(self, rid, int(dom), p0))
        self.trace = open(log_dir / 'world_trace.csv', 'w')
        self.trace.write('t,' + ','.join(f'{b.rid}_x,{b.rid}_y,{b.rid}_th,{b.rid}_v,{b.rid}_wall' for b in self.bots) + ',robot_gap\n')
        self.contacts = {'wall': 0, 'robot': 0}; self.t0 = time.monotonic(); self.min_gap = 9.0; self.min_wall = 9.0

    def raycast(self, lx, ly, a):
        rr = np.arange(0.05, 3.0, self.res / 2)
        X = lx + np.outer(np.cos(a), rr); Y = ly + np.outer(np.sin(a), rr)
        I = ((Y - self.org[1]) / self.res).astype(int); J = ((X - self.org[0]) / self.res).astype(int)
        ins = (I >= 0) & (I < self.occ.shape[0]) & (J >= 0) & (J < self.occ.shape[1])
        hit = np.zeros_like(ins); hit[ins] = self.occ[I[ins], J[ins]]
        first = np.where(hit.any(1), hit.argmax(1), -1)
        return np.where(first >= 0, rr[np.maximum(first, 0)], np.inf).astype(float)

    def wall_margin(self, x, y, th):
        """몸체 변 위 샘플 점의 벽까지 최소 거리 (0 이하 = 접촉)."""
        P = corners(x, y, th); best = 9.0
        for i in range(4):
            for f in np.linspace(0, 1, 5):
                px, py = P[i] + f * (P[(i + 1) % 4] - P[i])
                i_, j_ = int((py - self.org[1]) / self.res), int((px - self.org[0]) / self.res)
                c = self.clear[i_, j_] if 0 <= i_ < self.clear.shape[0] and 0 <= j_ < self.clear.shape[1] else 0.0
                best = min(best, c - self.res / 2)
        return best

    def run(self):
        dt, k = 1 / 30, 0; nxt = time.monotonic()
        while rclpy.ok(context=self.bots[0].ctx):
            for b in self.bots:
                b.step(dt)
            if k % 3 == 0:
                for b in self.bots:
                    b.scan([o for o in self.bots if o is not b])
            poses = [b.pose() for b in self.bots]
            walls = [self.wall_margin(*p) for p in poses]
            for p in poses:   # 몸체 사각형-원 최소 거리
                for ox, oy, rr in self.obst:
                    c, s_ = math.cos(-p[2]), math.sin(-p[2]); qx = c * (ox - p[0]) - s_ * (oy - p[1]); qy = s_ * (ox - p[0]) + c * (oy - p[1])
                    dx_ = max(abs(qx) - HALF, 0.0); dy_ = max(abs(qy) - HALF, 0.0); dd = math.hypot(dx_, dy_) - rr
                    self.min_obst = min(self.min_obst, dd)
                    if dd <= 0:
                        self.contacts['obst'] = self.contacts.get('obst', 0) + 1
            gap = rect_gap(corners(*poses[0]), corners(*poses[1])) if len(poses) == 2 else 9.0
            t = time.monotonic() - self.t0
            moving = any(abs(b.v) > 1e-3 for b in self.bots)
            if moving:
                self.min_gap = min(self.min_gap, gap); self.min_wall = min(self.min_wall, min(walls))
                for b, wv in zip(self.bots, walls):
                    if wv <= 0:
                        self.contacts['wall'] += 1
                        if self.contacts['wall'] % 30 == 1:
                            b.node.get_logger().error(f'CONTACT wall {b.rid} at {b.pose()[:2]}')
                if gap <= 0:
                    self.contacts['robot'] += 1
                    if self.contacts['robot'] % 30 == 1:
                        self.bots[0].node.get_logger().error(f'CONTACT robot-robot t={t:.1f}')
            if k % 3 == 0:
                self.trace.write(f'{t:.2f},' + ','.join(f'{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},{b.v:.3f},{wv:.3f}'
                                 for b, p, wv in zip(self.bots, poses, walls)) + f',{gap:.3f}\n')
            for b in self.bots:
                for _ in range(4):
                    b.ex.spin_once(timeout_sec=0)
            k += 1; nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))


def main():
    w = World(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:])
    try:
        w.run()
    except KeyboardInterrupt:
        pass
    finally:
        w.trace.close()
        print(f'contacts(frames)={w.contacts} min_robot_gap={w.min_gap:.3f} min_wall_margin={w.min_wall:.3f} min_obst={w.min_obst:.3f}', flush=True)


if __name__ == '__main__':
    main()
