"""사람 정지 판정 로직 (ROS 의존 없음, 단위: m, rad, s).

좌표: base 프레임 = 로봇 기준 x 앞, y 왼쪽. 카메라 link 프레임 = x 앞(광축), y 왼쪽, z 위.
- project_u: 카메라 link 좌표 점 -> 영상 가로 픽셀 u
- associate_box: 사람 박스 가로 범위에 들어오는 라이다 점으로 거리/횡위치 추정 (range_valid)
- PersonStopFSM: 보호 구역 안 사람 -> STOP, 불확실/전방 근처 -> SLOW, 일정 시간 비어야 GO
"""
import math

import numpy as np


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def scan_to_points(ranges, angle_min, angle_inc, rmin, rmax):
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    r, a = r[ok], a[ok]
    return np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1)


def transform(points, R, t):
    return points @ R.T + t


def project_u(p_cam, fx, cx):
    """카메라 link 프레임 점들 -> 가로 픽셀 u (앞쪽 점만 유효)."""
    front = p_cam[:, 0] > 0.05
    u = np.full(len(p_cam), np.nan)
    u[front] = cx - fx * p_cam[front, 1] / p_cam[front, 0]
    return u


def associate_box(box, u, p_base, shrink=0.15, min_points=2):
    """box=(x1,y1,x2,y2) px. 반환 dict(range_valid, forward, lateral, n_points)."""
    x1, _, x2, _ = box
    w = x2 - x1
    lo, hi = x1 + shrink * w, x2 - shrink * w
    sel = np.isfinite(u) & (u >= lo) & (u <= hi)
    pts = p_base[sel]
    if len(pts) < min_points:
        return {'range_valid': False, 'forward': None, 'lateral': None, 'n_points': int(len(pts))}
    d = np.hypot(pts[:, 0], pts[:, 1])
    near = pts[d <= d.min() + 0.25]   # 가장 가까운 덩어리(사람 다리)만 사용, 뒤쪽 벽은 제외
    if len(near) < 2:
        return {'range_valid': False, 'forward': None, 'lateral': None, 'n_points': int(len(pts))}
    return {'range_valid': True, 'forward': round(float(np.median(near[:, 0])), 3),
            'lateral': round(float(np.median(near[:, 1])), 3), 'n_points': int(len(near))}


def ground_point(u, v, fx, fy, cx, cy, R_bc, t_bc):
    """영상 픽셀 (u,v) 를 지나는 광선과 바닥(z=0, base 프레임) 교점 -> (forward, lateral) 또는 None.
    R_bc, t_bc: 카메라 link -> base 변환 (카메라 link: x 앞, y 왼쪽, z 위)."""
    d_c = np.array([1.0, -(u - cx) / fx, -(v - cy) / fy])
    d_b = R_bc @ d_c
    if d_b[2] >= -1e-6:          # 수평선 위쪽 -> 바닥과 안 만남
        return None
    s = -t_bc[2] / d_b[2]
    p = t_bc + s * d_b
    return float(p[0]), float(p[1])


def implied_height(box, cam_forward, fx, fy, cx, cy, R_bc, t_bc):
    """Height [m] of the box top if the object stands at cam_forward (floor contact).
    A real person or a wall behind the track gives far more than the 18-20 cm figure."""
    if cam_forward is None:
        return None
    x1, y1, x2, _ = box
    d_b = R_bc @ np.array([1.0, -(0.5 * (x1 + x2) - cx) / fx, -(y1 - cy) / fy])
    horiz = float(np.hypot(d_b[0], d_b[1]))
    if horiz < 1e-6:
        return None
    return float(t_bc[2] + max(cam_forward - t_bc[0], 0.0) * d_b[2] / horiz)


def camera_estimate(box, img_h, fx, fy, cx, cy, R_bc, t_bc, bottom_margin=3):
    """박스 아래 가운데(발 위치)로 바닥 거리 추정. 발이 화면 밖이면 feet_cut=True."""
    x1, _, x2, y2 = box
    if y2 >= img_h - bottom_margin:
        return {'cam_forward': None, 'cam_lateral': None, 'feet_cut': True}
    g = ground_point(0.5 * (x1 + x2), y2, fx, fy, cx, cy, R_bc, t_bc)
    if g is None:
        return {'cam_forward': None, 'cam_lateral': None, 'feet_cut': False}
    return {'cam_forward': round(g[0], 3), 'cam_lateral': round(g[1], 3), 'feet_cut': False}


def check_consistency(lidar, cam, rel_tol=0.3, abs_tol=0.15):
    """라이다 거리가 카메라 발 위치 추정과 맞지 않으면 range_valid=False (예: 인형이 라이다보다 낮아 뒤 벽을 찍음)."""
    out = dict(lidar)
    out.update(cam)
    out['lidar_mismatch'] = False
    if lidar['range_valid'] and cam['cam_forward'] is not None:
        tol = max(abs_tol, rel_tol * cam['cam_forward'])
        if abs(lidar['forward'] - cam['cam_forward']) > tol:
            out['range_valid'] = False
            out['lidar_mismatch'] = True
    return out


def box_bearing(box, fx, cx):
    """박스 중심의 방향각 [rad], 왼쪽 +."""
    uc = 0.5 * (box[0] + box[2])
    return math.atan2(-(uc - cx), fx)


class PersonStopFSM:
    GO, SLOW, STOP = 'GO', 'SLOW', 'STOP'

    def __init__(self, stop_depth=0.8, slow_depth=1.5, half_width=0.25,
                 uncertain_bearing_deg=15.0, clear_hold=1.0):
        self.stop_depth, self.slow_depth, self.half_width = stop_depth, slow_depth, half_width
        self.unc_bearing = math.radians(uncertain_bearing_deg)
        self.clear_hold = clear_hold
        self.state, self.reason = self.GO, ''
        self._last_hazard = None
        self._last_stop = None

    def person_level(self, p):
        """사람 한 명의 판정 수준 -> (GO|SLOW|STOP, 사유). 라이다 유효 -> 라이다, 아니면 카메라 발 위치,
        둘 다 없으면 방향만으로 보수 판정."""
        if p.get('range_valid'):
            fwd, lat, src = p['forward'], p['lateral'], ''
        elif p.get('cam_forward') is not None:
            fwd, lat, src = p['cam_forward'], p['cam_lateral'], '_cam'
        else:
            fwd = lat = None
        if fwd is not None:
            if abs(lat) <= self.half_width and 0.0 < fwd <= self.stop_depth:
                return self.STOP, f'person_in_zone{src}({fwd:.2f}m)'
            if abs(lat) <= self.half_width and fwd <= self.slow_depth:
                return self.SLOW, f'person_ahead{src}({fwd:.2f}m)'
            return self.GO, ''
        if abs(p['bearing']) <= self.unc_bearing:
            if p.get('feet_cut'):
                return self.STOP, 'person_too_close'     # 발이 화면 아래로 잘릴 만큼 가까움
            return self.SLOW, 'person_range_unknown'
        return self.GO, ''

    def classify(self, persons):
        """전체 요청 상태 = 사람별 수준 중 가장 위험한 것. 각 사람에 'role' 을 기록(표시용)."""
        rank = {self.GO: 0, self.SLOW: 1, self.STOP: 2}
        want, why = self.GO, ''
        for p in persons:
            lvl, reason = self.person_level(p)
            p['role'] = lvl
            if rank[lvl] > rank[want]:
                want, why = lvl, reason
        return want, why

    def update(self, persons, now, sensors_ok=True):
        if not sensors_ok:
            self.state, self.reason, self._last_hazard = self.STOP, 'sensor_stale', now
            self._last_stop = now
            return self.state
        want, why = self.classify(persons)
        if want != self.GO:
            # 더 위험한 쪽은 즉시, 완화는 유지시간 규칙으로
            if want == self.STOP:
                self._last_stop = now
            if want == self.STOP or self.state != self.STOP:
                self.state, self.reason = want, why
            elif self._last_stop is None or now - self._last_stop >= self.clear_hold:
                # STOP 구역에서 clear_hold 동안 벗어나 SLOW 구역에만 있으면 SLOW 로 완화 (11-25 실물: STOP 이 계속 남던 문제)
                self.state, self.reason = want, why
            self._last_hazard = now
        elif self.state != self.GO and (self._last_hazard is None or now - self._last_hazard >= self.clear_hold):
            self.state, self.reason = self.GO, 'zone_clear'
        return self.state
