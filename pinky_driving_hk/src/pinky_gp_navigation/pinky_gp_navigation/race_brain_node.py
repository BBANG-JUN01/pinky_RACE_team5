#!/usr/bin/env python3
"""1인 1로봇 레이싱용 '레이스 브레인' (로봇에서 실행, 로봇끼리 통신 없음).

각 팀원이 자기 로봇 하나를 맡아 이 노드의 전략 파라미터(yaml)를 바꿔 다른 팀원과 경주한다.
상대 로봇 정보는 **자기 라이다로만** 얻는다 (지도에 없는 점 덩어리 = 상대).

구성:  race_brain ──/<id>/gp/nav/mode {lane, speed}──▶ lap_follower ─▶ RPP ─▶ guard ─▶ /cmd_vel
       입력: /scan, TF(map→base_footprint), /<id>/gp/nav/status, path.json(lanes, sbs_zones, drs), 지도

판단 (0.1 s 마다):
  1. 상대 찾기: 스캔 점 → map 좌표. 벽(지도 점유 + 반경 wall_mask_m)에서 떨어진 점만 모아 덩어리로 묶고,
     크기 0.03–0.20 m 덩어리 중 가장 가까운 것 = 상대. 경로 인덱스로 투영해 앞뒤 거리(along)·좌우(lateral) 계산.
  2. 경주 규칙 (중앙 coordinator 와 같은 규칙을 각자 판단):
     - FOLLOW  앞차 몸체 간격 < follow_gap 이면 비례 감속, < stop_gap 이면 정지.
     - ATTACK  나란히 구간 공격 창에서 앞차 몸체 간격 < attack_gap → atk 차선(왼쪽 벽).
               DRS 검출선에서 앞차와 ≤ drs_gap 이면 DRS 구간 동안 base + drs_bonus (출발 후 반 바퀴 이상 달린 뒤부터,
               즉 첫 바퀴를 마치는 검출선부터 가능).
     - DEFEND  나란히 구간에서 상대가 왼쪽(atk 쪽)으로 옆/뒤에 붙으면 def 차선(오른쪽 벽)으로 자리 내줌.
     - 코너 진입 규칙: 구간 결정 지점에서 먼저 코너에 들어가는 쪽(앞선 쪽)은 유지, 늦은 쪽은 yield_speed 로 감속.
               동률(|차| ≤ tie_eps)이면 수비(def) 우선, 공격이 감속. 감속 쪽은 상대가 0.25 m 앞서면 경기선 복귀.
     - 정지 상대 회피: 앞차가 stall_time 동안 안 움직이면 나란히 구간에서 atk 차선으로 비켜 지나감.
  3. 안전 브레이크 (항상 최우선, 상대 추적과 무관): 몸체 폭 통로 안 전방 장애물(벽 제외)이
     brake_far 아래면 비례 감속, brake_stop 아래면 정지(HOLD).
출력 상태: /<id>/gp/brain/status (JSON) — 상대 거리, 현재 행동, 사유.
"""
import json, math, time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from PIL import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

BODY = 0.12


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RaceBrain(Node):
    def __init__(self):
        super().__init__('race_brain')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.rid = p('robot_id', 'robot_a')
        self.path_file = p('path_file', '')
        # ---- 전략 파라미터 (팀원이 바꾸는 값) ----
        self.base = p('base_speed', 0.15)          # 기본 속도 (guard 상한 0.25)
        self.drs_bonus = p('drs_bonus', 0.10)      # DRS 가속 (규칙 고정값, 11-27 합의 0.10)
        self.drs_gap = p('drs_gap', 1.0)           # DRS 자격: 검출선에서 앞차와 거리 ≤ 이 값
        self.attack_gap = p('attack_gap', 0.15)    # 몸체 간격 < 이 값이면 나란히 구간에서 공격
        self.attack_on = p('attack', True)
        self.defend_on = p('defend', True)
        self.follow_gap = p('follow_gap', 0.12)
        self.min_gap = p('min_gap', 0.04)
        self.stop_gap = p('stop_gap', 0.05)
        self.min_speed = p('min_speed', 0.02)
        self.yield_speed = p('yield_speed', 0.04)
        self.tie_eps = p('tie_eps', 0.03)
        self.stall_time = p('stall_time', 2.5)
        # ---- 안전/인식 파라미터 (바꾸지 말 것) ----
        self.brake_far = p('brake_far', 0.30)
        self.brake_stop = p('brake_stop', 0.11)
        self.wall_mask_m = p('wall_mask_m', 0.05)
        self.detect_range = p('detect_range', 1.6)
        # 실물: 옆 로봇이 라이다 높이에서 1~3 cm 폭, 점 4~6개로만 보임 (11-27 측정). 시뮬 몸체 12 cm 상자와 다름
        self.opp_min_ext = p('opp_min_ext', 0.008); self.opp_min_pts = int(p('opp_min_pts', 3))
        self.period = p('period', 0.1)
        self.first_lap_drs = p('first_lap_drs', False)
        self.start_lane = p('start_lane', 'main')   # 나란히 그리드: 바깥(왼쪽) 로봇 'atk', 안쪽 'def'
        self.vision_required = p('vision_required', False)   # True: race_event 끊기면 event_stale_speed 로 제한
        self.event_timeout = p('event_timeout', 1.0)
        self.event_stale_speed = p('event_stale_speed', 0.06)
        # ---- 사람 회피 (비전 /vision/person 위치 → 지도에 기억 → 그 앞뒤로만 경로를 옆으로 비킴) ----
        self.avoid_on = p('avoid_person', True)
        self.avoid_lookahead = p('avoid_lookahead', 1.5)   # 이 거리 안의 사람부터 회피 경로
        self.avoid_speed = p('avoid_speed', 0.10)          # 회피 중 상한
        self.person_r = p('person_radius', 0.04)           # 사람 모형 반지름 (라이다 단면)
        self.avoid_margin = p('avoid_margin', 0.06)        # 사람과 몸체 사이 여유
        self.avoid_wall = p('avoid_wall', 0.095)           # 회피 시 로봇 중심-벽 최소 거리 (몸체 반폭 0.06 + 2.5 cm)
        self.person_hold = p('person_hold', 6.0)           # 안 보여도 기억하는 시간 [s] (옆을 지날 때 카메라에서 빠짐)
        self.avoid_pass = p('avoid_pass', 0.25)            # 사람을 이만큼 지나면 회피 끝
        self.person_gone = p('person_gone', 1.5)          # 가까운데 라이다·카메라 모두 안 보이면 잊는 시간 [s]
        self.avoid_hold = p('avoid_hold', 0.25)            # 사람 중심 앞뒤로 비킨 채 유지하는 길이 [m]
        self.persons = []; self.dodge_sent = None; self.avoid_info = None
        self.pose_hist = []   # (epoch s, x, y, th) — 비전 촬영 시각의 위치로 사람 좌표 변환
        self.clusters = []    # 이번 스캔의 벽 아닌 덩어리 중심 (사람 위치 보정용)

        P = json.load(open(self.path_file)); self.P = P
        L = P['lanes']; self.C = np.array(L['center']); self.n = len(self.C)
        self.lanes = {k: np.array(v) for k, v in L.items() if k != 'center'}
        self.nrm = np.c_[-np.sin(self.C[:, 2]), np.cos(self.C[:, 2])]
        d = np.diff(np.r_[self.C[:, :2], self.C[:1, :2]], axis=0); self.ds = float(np.hypot(*d.T).mean())
        self.zones = P.get('sbs_zones', [])
        self.atk_lane = 'atk' if self.zones else 'pass'
        self.def_lane = 'def' if self.zones else 'main'
        if not self.zones and 'pass_zone' in P:
            za, zb = P['pass_zone']
            self.zones = [{'region': [za, zb], 'decide': zb - 8, 'attack_window': [za, zb - 12]}]
        drs = P.get('drs', {})
        self.drs_detect = drs.get('detect_idx'); self.drs_zone = drs.get('zone')
        self._load_map(Path(self.path_file).parent)

        ns = f'/{self.rid}/gp'
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, f'{ns}/nav/status', self.on_status, 10)
        self.create_subscription(String, f'{ns}/race_event', self.on_event, 10)   # vision_integration/vision_bridge.py
        self.ev, self.ev_t, self.finish_next_sent = None, 0.0, False
        self.laps_target = int(p('laps_target', 99))      # 체커 취소 시 되돌릴 목표 랩 (follower laps 와 같게)
        from std_msgs.msg import Empty
        from std_srvs.srv import Trigger
        self.Trigger = Trigger; self.start_cli = self.create_client(Trigger, f'{ns}/nav/start'); self.go_fut = None
        self.create_subscription(Empty, f'{ns}/race_go', self.on_go, 10)   # 심판 동시 출발 신호 → 로컬 nav/start
        self.mode_pub = self.create_publisher(String, f'{ns}/nav/mode', 10)
        self.stat_pub = self.create_publisher(String, f'{ns}/brain/status', 10)
        self.st = None; self.opp = None; self.front = self.front_all = self.front_noopp = 9.0; self.me = None
        self.act = 'CRUISE'; self.reason = ''; self.want = ('main', self.base); self.sent_at = 0.0
        self.zone_i = None; self.cool = set(); self.drs_lap = None; self.drs_ok = False
        self.opp_hist = []; self.started = None
        self.create_timer(self.period, self.tick)
        self.get_logger().info(f'race_brain {self.rid}: base {self.base} attack {self.attack_on} defend {self.defend_on} '
                               f'zones {[z["region"] for z in self.zones]} drs {self.drs_zone}')

    # ---------------------------------------------------------------- 지도
    def _load_map(self, md):
        m = yaml.safe_load(open(md / 'map.yaml')); self.res = m['resolution']; self.org = m['origin']
        img = np.array(Image.open(md / m['image']))[::-1]
        occ = img != 254                         # 점유 + 미지 = 벽
        r = int(math.ceil(self.wall_mask_m / self.res)); mask = occ.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    mask |= np.roll(np.roll(occ, dy, 0), dx, 1)
        self.wall = mask
        # 회피용: 중심선 각 점에서 로봇 중심이 갈 수 있는 좌우 한계 (벽과 avoid_wall 이상)
        from scipy import ndimage
        clear = ndimage.distance_transform_edt(~occ) * self.res
        offs = np.arange(-0.45, 0.4501, 0.005); self.lat_lo = np.zeros(self.n); self.lat_hi = np.zeros(self.n)
        for i in range(self.n):
            X = self.C[i, 0] + offs * self.nrm[i, 0]; Y = self.C[i, 1] + offs * self.nrm[i, 1]
            I = np.clip(((Y - self.org[1]) / self.res).astype(int), 0, occ.shape[0] - 1)
            J = np.clip(((X - self.org[0]) / self.res).astype(int), 0, occ.shape[1] - 1)
            free = clear[I, J] >= self.avoid_wall; k0 = int(np.argmin(np.abs(offs - self.lanes['main'][i])))
            if not free[k0]:
                self.lat_lo[i] = self.lat_hi[i] = self.lanes['main'][i]; continue
            a = k0
            while a > 0 and free[a - 1]:
                a -= 1
            b = k0
            while b < len(offs) - 1 and free[b + 1]:
                b += 1
            self.lat_lo[i], self.lat_hi[i] = offs[a], offs[b]

    def is_wall(self, X, Y):
        I = ((Y - self.org[1]) / self.res).astype(int); J = ((X - self.org[0]) / self.res).astype(int)
        ok = (I >= 0) & (I < self.wall.shape[0]) & (J >= 0) & (J < self.wall.shape[1])
        w = np.ones(len(X), bool); w[ok] = self.wall[I[ok], J[ok]]; return w

    # ---------------------------------------------------------------- 입력
    def on_status(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if self.st is None:
            self.st = {}
        self.st.update(d)

    def on_go(self, _):
        if self.st and self.st.get('state') == 'READY' and self.go_fut is None and self.start_cli.service_is_ready():
            self.go_fut = self.start_cli.call_async(self.Trigger.Request())
            self.get_logger().info('race_go -> nav/start')

    def on_event(self, m):
        try:
            self.ev = json.loads(m.data); self.ev_t = time.monotonic()
        except ValueError:
            pass

    def event(self):
        """현재 경기 이벤트 제한 (깃발·사람). 없으면 제한 없음."""
        fresh = self.ev is not None and time.monotonic() - self.ev_t < self.event_timeout
        if fresh:
            return self.ev
        if self.vision_required:
            return {'speed_cap': self.event_stale_speed, 'stop': False, 'no_overtake': True, 'no_drs': True,
                    'finish_next': False, 'why': 'EVENT_STALE', 'race': '?', 'person': '?'}
        return None

    def lookup(self, frame):
        try:
            t = self.tf.lookup_transform('map', frame, Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def on_scan(self, s):
        me = self.lookup('base_footprint'); lid = self.lookup(s.header.frame_id)
        if me is None or lid is None:
            return
        self.me = me
        tnow = time.time(); self.pose_hist.append((tnow, *me)); self.pose_hist = [h for h in self.pose_hist if tnow - h[0] < 1.5]
        r = np.array(s.ranges); a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > 0.06) & (r < self.detect_range); r, a = r[ok], a[ok]
        X = lid[0] + r * np.cos(a + lid[2]); Y = lid[1] + r * np.sin(a + lid[2])
        keep = ~self.is_wall(X, Y); X, Y = X[keep], Y[keep]
        # 안전 브레이크: 몸체 폭 통로 전방 (벽 제외 점)
        c, sn = math.cos(me[2]), math.sin(me[2]); fx = (X - me[0]) * c + (Y - me[1]) * sn; fy = -(X - me[0]) * sn + (Y - me[1]) * c
        cor = (fx > 0.03) & (np.abs(fy) < BODY / 2 + 0.015)
        self.front_all = float(fx[cor].min()) if cor.any() else 9.0
        # 기억한 사람 확인 (라이다): 라이다로 한 번이라도 본 사람만. 사람 모형은 라이다 높이(약 12.5 cm)보다
        # 낮아 안 보이는 경우가 많다 (2026-11-27 실물: 안 보이는 모형을 잊고 돌아와 충돌) → 그런 사람은 카메라로만 판단.
        tm = time.monotonic(); live = []
        for q in self.persons:
            if math.hypot(q['x'] - me[0], q['y'] - me[1]) < 0.9:
                if len(X) and float(np.min(np.hypot(X - q['x'], Y - q['y']))) < 0.10:
                    q['lidar_t'] = tm
                elif 'lidar_t' in q and tm - max(q['t'], q['lidar_t']) > self.person_gone:
                    self.get_logger().info(f"person gone (lidar) ({q['x']:.2f}, {q['y']:.2f})"); continue
            live.append(q)
        self.persons = live
        # 상대: 덩어리 묶기 (각도 순서 인접 + 거리)
        best = None
        if len(X):
            groups, cur = [], [0]
            for i in range(1, len(X)):
                if math.hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]) < 0.06:
                    cur.append(i)
                else:
                    groups.append(cur); cur = [i]
            groups.append(cur)
            if len(groups) > 1 and math.hypot(X[0] - X[-1], Y[0] - Y[-1]) < 0.06:   # 360° 이음
                groups[0] = groups[-1] + groups[0]; groups.pop()
            self.clusters = [(float(X[g].mean()), float(Y[g].mean())) for g in groups if len(g) >= 2]
            for g in groups:
                gx, gy = X[g], Y[g]; ext = math.hypot(gx.max() - gx.min(), gy.max() - gy.min())
                if len(g) < self.opp_min_pts or ext < self.opp_min_ext or ext > 0.22:
                    continue
                cx, cy = gx.mean(), gy.mean(); dist = math.hypot(cx - me[0], cy - me[1])
                if any(math.hypot(cx - q['x'], cy - q['y']) < 0.20 for q in self.persons):
                    continue   # 사람 모형 덩어리는 상대 로봇이 아님
                if dist > 1e-3:   # 보이는 면 → 몸체 중심 쪽으로 약 0.04 m 보정
                    cx += 0.04 * (cx - me[0]) / dist; cy += 0.04 * (cy - me[1]) / dist
                if best is None or dist < best[2]:
                    best = (cx, cy, dist, g)
        if best is not None:   # 상대 덩어리를 뺀 전방 거리 (상대가 확실히 옆 차선이면 이것으로 브레이크)
            m_ = cor.copy(); m_[best[3]] = False
            self.front_noopp = float(fx[m_].min()) if m_.any() else 9.0
        else:
            self.front_noopp = self.front_all
        now = time.monotonic()
        if best is not None:
            self.opp = {'x': best[0], 'y': best[1], 't': now}
            self.opp_hist.append((now, best[0], best[1])); self.opp_hist = [h for h in self.opp_hist if now - h[0] < self.stall_time + 0.5]
        elif self.opp and now - self.opp['t'] > 0.6:
            self.opp = None

    # ---------------------------------------------------------------- 기하
    def idx_of(self, x, y, around=None):
        if around is None:
            k = np.arange(self.n)
        else:
            k = np.arange(around - 45, around + 46) % self.n
        d = (self.C[k, 0] - x) ** 2 + (self.C[k, 1] - y) ** 2; i = int(k[int(np.argmin(d))])
        lat = float((x - self.C[i, 0]) * self.nrm[i, 0] + (y - self.C[i, 1]) * self.nrm[i, 1]); return i, lat

    def rel(self, p, s0):
        return (p - s0) % self.n

    def zone_window(self, i):
        for zi, z in enumerate(self.zones):
            s0, e0 = z['attack_window']
            if self.rel(i, s0) <= self.rel(e0, s0):
                return zi
        return None

    def zone_region(self, i):
        for zi, z in enumerate(self.zones):
            if self.rel(i, z['region'][0]) <= self.rel(z['region'][1], z['region'][0]):
                return zi
        return None

    def past_decide(self, i, zi):
        z = self.zones[zi]; s0 = z['region'][0]
        return self.rel(z['decide'], s0) <= self.rel(i, s0) <= self.rel(z['region'][1], s0) + 3

    def in_range(self, i, a, b):
        return self.rel(i, a % self.n) <= self.rel(b % self.n, a % self.n)

    def opp_stalled(self):
        h = self.opp_hist
        if not h or h[-1][0] - h[0][0] < self.stall_time:
            return False
        return max(math.hypot(x - h[-1][1], y - h[-1][2]) for _, x, y in h) < 0.03

    def _start_lane_name(self):
        return self.atk_lane if self.start_lane == 'atk' else self.def_lane

    # ---------------------------------------------------------------- 출력
    def mode(self, lane, speed, why):
        speed = round(max(0.0, speed), 3)
        if (lane, speed) != self.want or time.monotonic() - self.sent_at > 1.0:
            if lane != self.want[0] or abs(speed - self.want[1]) > 0.009 or time.monotonic() - self.sent_at > 1.0:
                self.mode_pub.publish(String(data=json.dumps({'lane': lane, 'speed': speed})))
                self.want = (lane, speed); self.sent_at = time.monotonic()
        self.reason = why

    # ---------------------------------------------------------------- 사람 회피
    def update_persons(self, ev):
        now = time.monotonic(); new = []
        if ev and self.me is not None:
            for q in ev.get('persons') or []:          # 로봇 기준 (x 앞, y 왼쪽) → 촬영 시각의 지도 위치로 변환
                pose = self.me
                if q.get('stamp') and self.pose_hist:
                    pose = min(self.pose_hist, key=lambda h: abs(h[0] - q['stamp']))[1:]
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                new.append((pose[0] + q['fwd'] * c - q['lat'] * s_, pose[1] + q['fwd'] * s_ + q['lat'] * c))
            for q in ev.get('persons_map') or []:
                new.append((q['x'], q['y']))
        for i, (x, y) in enumerate(new):      # 라이다 덩어리가 가까이 있으면 그 위치로 (라이다가 더 정확)
            near = [c for c in self.clusters if math.hypot(c[0] - x, c[1] - y) < 0.2]
            if near:
                new[i] = min(near, key=lambda c: math.hypot(c[0] - x, c[1] - y))
        for x, y in new:
            for q in self.persons:
                if math.hypot(x - q['x'], y - q['y']) < 0.25:   # 위치 추정 흔들림(지연·회전) 흡수
                    q['x'] += 0.3 * (x - q['x']); q['y'] += 0.3 * (y - q['y']); q['t'] = now; break
            else:
                self.persons.append({'x': x, 'y': y, 't': now})
                self.get_logger().info(f'person at map ({x:.2f}, {y:.2f})')
        # 기억한 사람 확인 (카메라): 카메라가 확실히 보는 위치(정면 0.35~1.2 m, ±22°)인데 person_gone 초 동안
        # 인식이 없으면 치운 것 → 잊음. 옆을 지나는 중(시야 밖)이면 지나갈 때까지 기억.
        cam_ok = bool(ev) and ev.get('why') != 'EVENT_STALE'
        # 비전 사람 상태가 GO(아무도 안 보임, 너무 가까움도 아님)로 이어진 시간 → 바로 앞(0.35 m 안) 기억 정리에 씀
        if not cam_ok or ev.get('person') != 'GO':
            self.person_go_t = None
        elif getattr(self, 'person_go_t', None) is None:
            self.person_go_t = now
        go_long = getattr(self, 'person_go_t', None) is not None and now - self.person_go_t > self.person_gone
        if cam_ok and self.me is not None:
            c, s_ = math.cos(self.me[2]), math.sin(self.me[2]); live = []
            for q in self.persons:
                dx, dy = q['x'] - self.me[0], q['y'] - self.me[1]; f = dx * c + dy * s_; l = -dx * s_ + dy * c
                if 0.35 < f < 1.2 and abs(math.atan2(l, f)) < 0.38 and now - q['t'] > self.person_gone:
                    self.get_logger().info(f"person gone (camera) ({q['x']:.2f}, {q['y']:.2f})"); continue
                # 바로 앞(0.35 m 안, 정면)에 기억만 남아 멈춘 경우 (11-27 실물: 모형을 치웠는데 0.25 m 앞 기억으로 계속 정지).
                # 정말 있으면 비전이 STOP(너무 가까움 포함)을 내므로, GO 가 person_gone 초 넘게 이어지면 치운 것 → 잊음
                if 0.0 < f <= 0.35 and abs(l) < 0.15 and go_long and now - q['t'] > self.person_gone:
                    self.get_logger().info(f"person gone (camera, close) ({q['x']:.2f}, {q['y']:.2f})"); continue
                live.append(q)
            self.persons = live
        # 앞이나 옆 가까이(카메라 시야 밖일 수 있음)에 있는 사람은 지나갈 때까지 기억, 나머지는 person_hold 초
        self.persons = [q for q in self.persons if q.get('near') or now - q['t'] < self.person_hold]

    def send_dodge(self, d):
        if d != self.dodge_sent:
            self.mode_pub.publish(String(data=json.dumps({'dodge': d}))); self.dodge_sent = d

    def avoid_plan(self, st, my):
        """가장 가까운 앞쪽 사람 → (속도 상한 또는 None, 사유). 회피 경로는 follower 에 dodge 로 보냄."""
        self.avoid_info = None
        ev = self.event() or {}
        if not self.avoid_on or not self.persons:
            self.send_dodge(None)
            if 'PERSON_AVOID' in (ev.get('why') or ''):     # 비전은 사람을 봤는데 위치를 아직 모름 → 감속
                return self.event_stale_speed, 'person seen, position unknown -> slow'
            return None, ''
        best = None; keep = []
        for q in self.persons:
            ip, lp = self.idx_of(q['x'], q['y'], my)
            k = ((ip - my + self.n // 2) % self.n) - self.n // 2; along = k * self.ds
            if along <= -(self.avoid_hold + 0.05):
                continue                                   # 지나감 → 잊음
            keep.append(q); q['near'] = along < 0.5
            if along < self.avoid_lookahead and (best is None or along < best[0]):
                best = (along, ip, lp, k)
        self.persons = keep
        if best is None:
            self.send_dodge(None); return None, ''
        along, ip, lp, k = best
        need = self.person_r + BODY / 2 + self.avoid_margin
        cur = float(self.lanes[self.want[0]][ip]) if self.want[0] in self.lanes else float(self.lanes['main'][ip])
        opts = []; qb = min(self.persons, key=lambda q: math.hypot(q['x'] - self.C[ip, 0], q['y'] - self.C[ip, 1]))
        bad_side = None    # 상대 로봇이 사람 근처에 있으면 상대 쪽으로는 비키지 않음 (둘이 같은 쪽으로 몰리는 것 방지)
        if self.opp is not None:
            oi, ol = self.idx_of(self.opp['x'], self.opp['y'], ip)
            if abs(((oi - ip + self.n // 2) % self.n) - self.n // 2) * self.ds < 0.8:
                bad_side = 'L' if ol > lp else 'R'
        for side, (lo, hi) in (('L', (lp + need, self.lat_hi[ip])), ('R', (self.lat_lo[ip], lp - need))):
            if lo <= hi:
                off = min(max(cur, lo), hi)
                opts.append((side == bad_side, 0 if qb.get('side') == side else 1, abs(off - cur), -(hi - lo), off, side))   # 한번 정한 쪽 유지
        if not opts:
            self.send_dodge(None)
            self.avoid_info = {'along': round(along, 2), 'lat': round(lp, 3), 'off': None}
            return (0.0 if along < 0.35 else self.avoid_speed), f'person {along:.2f} m: no room -> stop'
        *_, off, side_ = sorted(opts)[0]; qb['side'] = side_
        prev = self.dodge_sent
        u = int(st['progress']) + k
        if prev is None or abs(prev['off'] - off) > 0.015 or abs(prev['u'] - u) > 2:
            self.send_dodge({'u': u, 'off': round(off, 3), 'half_m': self.avoid_hold, 'ramp_m': 0.45})
        self.avoid_info = {'along': round(along, 2), 'lat': round(lp, 3), 'off': round(off, 3)}
        side = 'left' if off > lp else 'right'
        return self.avoid_speed, f'avoid person {along:.2f} m -> {side} {off:+.2f}'

    # ---------------------------------------------------------------- 판단
    def tick(self):
        st = self.st
        if st is None or self.me is None or 'progress' not in st:
            return
        state = st.get('state')
        if state in ('DONE', 'FAILED') or (state not in ('RUNNING', 'HOLD', 'WAIT_RETRY')):
            if state == 'READY':
                if self.start_lane != 'main' and self.want[0] != self._start_lane_name():
                    self.mode(self._start_lane_name(), self.base, 'grid lane')
                self.publish_status(None, None)
            return
        if self.started is None:
            self.started = time.monotonic()
            zr0 = self.zone_region(st['progress'] % self.n)
            if self.start_lane != 'main' and zr0 is not None:   # 나란히 출발: 첫 구간 결정 지점까지 공격/수비 상태로 시작
                self.act, self.zone_i = ('ATTACK' if self.start_lane == 'atk' else 'DEFEND'), zr0
                self.cool.add((zr0, 0))
        lap = st['progress'] // self.n
        my = st['progress'] % self.n
        along = lat_o = None; lat_me = self.idx_of(self.me[0], self.me[1], my)[1]
        if self.opp:
            oi, lat_o = self.idx_of(self.opp['x'], self.opp['y'], my)
            k = ((oi - my + self.n // 2) % self.n) - self.n // 2
            along = k * self.ds                                    # + 면 상대가 앞
        body = None if along is None else abs(along) - BODY
        side_by_side = lat_o is not None and abs(lat_o - lat_me) > BODY + 0.02   # 상대가 확실히 옆 차선
        self.front = self.front_noopp if side_by_side else self.front_all
        lane, spd, why = 'main', self.base, 'cruise'
        finished = bool(st.get('finished'))
        ev = self.event()
        self.update_persons(ev)
        if ev and ev.get('finish_next') and not self.finish_next_sent and not finished:   # 체커: 다음 결승선에서 종료
            self.mode_pub.publish(String(data=json.dumps({'finish_next': True}))); self.finish_next_sent = True
        elif ev and 'finish_next' in ev and not ev['finish_next'] and self.finish_next_sent and not finished \
                and ev.get('why') != 'EVENT_STALE':                                       # 체커 취소(이벤트 리셋) → 목표 랩 복원
            self.mode_pub.publish(String(data=json.dumps({'laps': self.laps_target}))); self.finish_next_sent = False
            self.get_logger().warn(f'checkered cancelled -> laps {self.laps_target}')
        if ev and ev.get('no_overtake') and self.act in ('ATTACK', 'CORNER_KEEP'):      # 옐로: 추월 중단 (나란히면 감속해 뒤로)
            self.act = 'YIELD_ATK' if along is not None and abs(along) < 0.30 else 'CRUISE'
        if ev and ev.get('no_drs'):
            self.drs_ok = False

        # DRS 자격 (검출선 통과 중 앞차 거리)
        # 11-28 실물: 1바퀴를 돌고 검출선(idx -12)에 처음 닿을 때 progress 가 아직 n 미만(lap 0)이라
        #   'lap > 0' 조건에 막혀 첫 DRS 기회가 사라짐 → 출발 후 반 바퀴 이상 달렸으면 자격 판정.
        #   또 검출선 3점(약 15 cm) 구간의 첫 틱 한 번만 보던 것을, 구간 안 어느 틱이든 앞차가 보이면 인정
        #   (라이다 상대 검출이 틱마다 끊겨 None 이 섞임).
        if self.drs_detect is not None:
            if self.in_range(my, self.drs_detect, self.drs_detect + 2):
                if self.drs_lap != lap:
                    self.drs_lap = lap; self.drs_ok = False
                if (st['progress'] >= self.n // 2 or self.first_lap_drs) and not (ev and ev.get('no_drs')):
                    self.drs_ok = self.drs_ok or (along is not None and 0 < along <= self.drs_gap)
            if self.drs_zone and not self.in_range(my, self.drs_detect, self.drs_zone[1]):
                self.drs_ok = False

        zi_r = self.zone_region(my)
        if self.act in ('ATTACK', 'CORNER_KEEP', 'YIELD_ATK', 'DEFEND', 'YIELD_DEF') and (zi_r is None or zi_r != self.zone_i):
            self.act = 'CRUISE'                                    # 구간 끝 → 경기선 복귀 (차선이 이미 main 으로 taper)
        if finished:
            self.act = 'CRUISE'
            blocked = self.front < self.brake_far or (along is not None and 0 < along < 0.45)
            if blocked and state in ('RUNNING', 'HOLD', 'WAIT_RETRY'):   # 결승 뒤 앞에 차/장애물 → 더 가지 말고 제자리 종료
                self.mode_pub.publish(String(data=json.dumps({'speed': 0.0, 'finish_here': True})))
                self.want = (self.want[0], 0.0); self.reason = 'finished, blocked -> finish_here'
                self.publish_status(along, lat_o); return

        if self.act == 'CRUISE' and not finished and along is not None and self.zones and not (ev and ev.get('no_overtake')):
            zw = self.zone_window(my)
            if (self.attack_on and zw is not None and 0 < along and body < self.attack_gap
                    and (zw, lap) not in self.cool):
                self.act, self.zone_i = 'ATTACK', zw; self.cool.add((zw, lap))
            elif self.attack_on and zw is not None and 0 < along < 0.6 and self.opp_stalled():
                self.act, self.zone_i = 'ATTACK', zw
            elif (self.defend_on and zi_r is not None and -0.35 < along < 0.10 and lat_o is not None
                  and lat_o > lat_me + 0.06):
                self.act, self.zone_i = 'DEFEND', zi_r

        if self.act == 'ATTACK':
            lane, spd, why = self.atk_lane, self.base, f'attack (body {body:.2f})' if body is not None else 'attack'
            if self.past_decide(my, self.zone_i):
                lead = -along if along is not None else 1.0
                if lead > self.tie_eps:
                    self.act = 'CORNER_KEEP'
                else:
                    self.act = 'YIELD_ATK'
        if self.act == 'CORNER_KEEP':
            lane, spd, why = self.atk_lane, self.base, 'corner first -> keep'
            if along is None or -along >= 0.25:
                self.act = 'CRUISE'
        if self.act == 'YIELD_ATK':
            lane, spd, why = self.atk_lane, self.yield_speed, 'corner late -> slow'
            if along is None or along >= 0.25:
                self.act = 'CRUISE'
        if self.act == 'DEFEND':
            lane, spd, why = self.def_lane, self.base, 'defend (make room)'
            if along is None or along < -0.5:
                self.act = 'CRUISE'
            elif self.past_decide(my, self.zone_i) and along > self.tie_eps and body is not None and body < 0.15:
                self.act = 'YIELD_DEF'
        if self.act == 'YIELD_DEF':
            lane, spd, why = self.def_lane, self.yield_speed, 'corner late -> slow'
            if along is None or along >= 0.25:
                self.act = 'CRUISE'

        if self.act == 'CRUISE':
            lane, spd, why = 'main', self.base, 'cruise'
            if along is not None and 0 < along and body < self.follow_gap:
                spd = max(self.min_speed, self.base * max(0.0, body - self.min_gap) / (self.follow_gap - self.min_gap))
                why = f'follow (body {body:.2f})'
                if body < self.stop_gap or (self.opp_stalled() and body < self.stop_gap + 0.05):
                    spd, why = 0.0, f'stop behind (body {body:.2f})'
        if self.drs_ok and self.act in ('CRUISE', 'ATTACK', 'CORNER_KEEP') and self.drs_zone and self.in_range(my, *self.drs_zone) and spd >= self.base:
            spd, why = self.base + self.drs_bonus, why + ' +DRS'
        # 사람 회피 (정지 대신 비켜 감, 공간이 없을 때만 정지)
        av_cap, av_why = self.avoid_plan(st, my)
        if av_cap is not None and av_cap < spd:
            spd, why = av_cap, av_why
        elif av_cap is not None:
            why = why + ' | ' + av_why
        # 경기 이벤트 제한 (사람 정지·레드 = 0, 사람 감속 = 상한, 옐로 = 속도 비율)
        if ev and ev.get('speed_scale') is not None:
            spd, why = spd * float(ev['speed_scale']), why + f' x{ev["speed_scale"]} {ev.get("why")}'
        if ev and ev.get('speed_cap') is not None and ev['speed_cap'] < spd:
            spd, why = ev['speed_cap'], f'EVENT {ev.get("why")}'
        # 안전 브레이크 (최우선)
        if self.front < self.brake_far:
            cap = 0.0 if self.front < self.brake_stop else self.base * (self.front - self.brake_stop) / (self.brake_far - self.brake_stop)
            if cap < spd:
                spd, why = max(cap, 0.0 if cap == 0.0 else self.min_speed), f'BRAKE front {self.front:.2f}'
        self.mode(lane, spd, why)
        self.publish_status(along, lat_o)

    def publish_status(self, along, lat_o):
        st = self.st or {}
        ev = self.event()
        d = {'event': None if ev is None else ev.get('why'), 'act': self.act, 'why': self.reason, 'lane': self.want[0], 'speed': self.want[1], 'front': round(self.front, 3),
             'avoid': self.avoid_info, 'persons': len(self.persons),
             'opp_along': None if along is None else round(along, 3), 'opp_lat': None if lat_o is None else round(lat_o, 3),
             'drs': self.drs_ok, 'progress': st.get('progress'), 'state': st.get('state'), 'laps_done': st.get('laps_done'),
             'finished': st.get('finished'), 'finish_time': st.get('finish_time'), 'lap_times': st.get('lap_times')}
        self.stat_pub.publish(String(data=json.dumps(d)))


def main():
    rclpy.init(); n = RaceBrain()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.mode_pub.publish(String(data=json.dumps({'speed': 0.0})))
        except Exception:
            pass
        n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
