"""A/S03. 매핑 주행 기록(odom 자세 + LaserScan)으로 지도·중심선 경로를 만든다 (ROS 비의존, numpy/scipy).

흐름: odom 자세 → 루프 보정(시작/끝 겹침 스캔 ICP, 오차를 경로 길이에 비례 분배)
      → occupancy grid → 주행 궤적을 양쪽 벽 중점으로 이동·평활 → 폐곡선 경로 → 전 구간 여유 검사.
2026-11-25 실측: slam_toolbox 스캔 정합이 좁은 S자 구간에서 회전 오정합, 바퀴 odom이 더 정확했다.
grid 값: 254 free, 0 occupied, 205 unknown (map_server trinary 규약).
"""
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

FREE, OCC, UNKNOWN = 254, 0, 205


# ---------------------------------------------------------------- 기하 도우미
def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def path_length(xy):
    xy = np.asarray(xy, float)
    return np.concatenate([[0.], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


def scan_points(pose, angles, ranges, lidar_xy=(0., 0.), lidar_yaw=0., max_range=2.0, min_range=0.05):
    """한 스캔의 hit 점(world)과 라이다 원점(world)을 반환."""
    x, y, th = pose
    r = np.asarray(ranges, float); a = np.asarray(angles, float)
    ok = np.isfinite(r) & (r > min_range) & (r < max_range)
    c, s = math.cos(th), math.sin(th)
    ox, oy = x + c * lidar_xy[0] - s * lidar_xy[1], y + s * lidar_xy[0] + c * lidar_xy[1]
    g = th + lidar_yaw + a[ok]
    return np.c_[ox + r[ok] * np.cos(g), oy + r[ok] * np.sin(g)], (ox, oy)


# ---------------------------------------------------------------- 루프 보정
def icp_2d(src, dst, iters=40, max_pair=0.10):
    """src를 dst에 맞추는 강체 변환 (dx, dy, dth, rms, 사용 점 비율). p' = R p + t."""
    src = np.asarray(src, float); dst = np.asarray(dst, float)
    tree = cKDTree(dst); R = np.eye(2); t = np.zeros(2)
    rms, frac = float('inf'), 0.
    for _ in range(iters):
        cur = src @ R.T + t
        d, j = tree.query(cur)
        m = d < max_pair
        if m.sum() < 20:
            raise ValueError('ICP: too few correspondences')
        a, b = cur[m], dst[j[m]]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        dR = (U @ Vt).T
        if np.linalg.det(dR) < 0:
            Vt[1] *= -1; dR = (U @ Vt).T
        R, t = dR @ R, dR @ t + (cb - dR @ ca)
        rms, frac = float(np.sqrt(np.mean(d[m] ** 2))), float(m.mean())
    return float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0]), rms, frac


def find_loop_closure(xy, min_fraction=0.6, first_within=None, min_s=2.0):
    """출발점에 다시 가장 가까워지는 인덱스 (경로 길이 min_fraction 이후에서 탐색).
    first_within(m)을 주면 여러 바퀴 bag에서 min_s 이후 처음으로 출발점 first_within 안에 들어온 구간의 최근접점(첫 바퀴)."""
    s = path_length(xy)
    if first_within is not None:
        d = np.linalg.norm(np.asarray(xy) - xy[0], axis=1)
        near = np.where((s >= min_s) & (d <= first_within))[0]
        if near.size:
            run = near[: np.argmax(np.diff(np.r_[near, near[-1] + 2]) > 1) + 1]   # 첫 연속 구간
            k = run[np.argmin(d[run])]
            return int(k), float(s[k]), float(d[k])
    cand = np.where(s >= min_fraction * s[-1])[0]
    if cand.size == 0:
        raise ValueError('trajectory too short for loop closure')
    k = cand[np.argmin(np.linalg.norm(np.asarray(xy)[cand] - xy[0], axis=1))]
    return int(k), float(s[k]), float(np.linalg.norm(xy[k] - xy[0]))


def apply_loop_correction(poses, s, s_close, T):
    """s∈[0,s_close]는 f=s/s_close 비율만큼, 이후는 전체 T 적용. poses: (N,3) x,y,th."""
    poses = np.asarray(poses, float); dx, dy, dth = T
    f = np.clip(np.asarray(s) / s_close, 0., 1.)[:, None]
    ang = f[:, 0] * dth
    c, sn = np.cos(ang), np.sin(ang)
    x = c * poses[:, 0] - sn * poses[:, 1] + f[:, 0] * dx
    y = sn * poses[:, 0] + c * poses[:, 1] + f[:, 0] * dy
    return np.c_[x, y, poses[:, 2] + ang]


# ---------------------------------------------------------------- occupancy grid
def build_grid(scans, res=0.02, pad=0.2, ray_samples=40, hit_ratio=0.25, min_hits=2):
    """scans: [(hits(N,2), origin(x,y))]. 반환 (img[row0=아래], origin_xy)."""
    hits_all = np.vstack([h for h, _ in scans if len(h)])
    mn = hits_all.min(0) - pad; mx = hits_all.max(0) + pad
    W, H = np.ceil((mx - mn) / res).astype(int)
    hit = np.zeros((H, W)); seen = np.zeros((H, W))
    fr = np.linspace(0, 0.97, ray_samples)[:, None]
    for h, (ox, oy) in scans:
        if not len(h):
            continue
        px = ox + fr * (h[:, 0] - ox); py = oy + fr * (h[:, 1] - oy)
        np.add.at(seen, (((py - mn[1]) / res).astype(int).ravel(), ((px - mn[0]) / res).astype(int).ravel()), 1)
        np.add.at(hit, (((h[:, 1] - mn[1]) / res).astype(int), ((h[:, 0] - mn[0]) / res).astype(int)), 1)
    occ = hit >= np.maximum(min_hits, hit_ratio * seen)
    img = np.full((H, W), UNKNOWN, np.uint8)
    img[(seen >= 2) & ~occ] = FREE
    img[occ] = OCC
    return img, (float(mn[0]), float(mn[1]))


def clean_track(img, keep_xy, origin, res, close_iter=1):
    """주행 궤적이 지나는 free 영역만 남기고, 작은 구멍을 메운다."""
    free = img == FREE
    lab, n = ndimage.label(free)
    ij = world_to_grid(np.asarray(keep_xy), origin, res)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < img.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < img.shape[1])
    ids = set(lab[ij[ok, 0], ij[ok, 1]]) - {0}
    track = np.isin(lab, list(ids))
    track = ndimage.binary_closing(track, iterations=close_iter) & (img != OCC)
    out = img.copy()
    out[(img == FREE) & ~track] = UNKNOWN
    return out


def world_to_grid(xy, origin, res):
    xy = np.atleast_2d(xy)
    return np.c_[((xy[:, 1] - origin[1]) / res).astype(int), ((xy[:, 0] - origin[0]) / res).astype(int)]


def clearance_map(img, res):
    """각 셀에서 free가 아닌 셀(벽·미관측)까지 거리 [m]."""
    return ndimage.distance_transform_edt(img == FREE) * res


# ---------------------------------------------------------------- 중심선
def resample_loop(xy, step):
    xy = np.asarray(xy, float)
    closed = np.vstack([xy, xy[:1]])
    s = path_length(closed)
    n = max(8, int(round(s[-1] / step)))
    t = np.linspace(0, s[-1], n, endpoint=False)
    return np.c_[np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])]


def smooth_loop(xy, sigma_pts):
    return np.c_[ndimage.gaussian_filter1d(xy[:, 0], sigma_pts, mode='wrap'),
                 ndimage.gaussian_filter1d(xy[:, 1], sigma_pts, mode='wrap')]


def loop_normals(xy):
    d = np.roll(xy, -1, 0) - np.roll(xy, 1, 0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    return np.c_[-d[:, 1], d[:, 0]]  # 왼쪽 법선


def wall_distance(img, origin, res, p, direction, max_dist):
    """p에서 direction으로 free가 끝나는 거리. 못 찾으면 None."""
    for dist in np.arange(res, max_dist, res / 2):
        i, j = world_to_grid(p + dist * direction, origin, res)[0]
        if not (0 <= i < img.shape[0] and 0 <= j < img.shape[1]) or img[i, j] != FREE:
            return dist
    return None


def center_path(img, origin, res, traj_xy, step=0.02, out_step=0.05, max_side=0.45,
                iterations=3, smooth_m=0.12):
    """주행 궤적을 양쪽 벽 중점으로 반복 이동·평활한 폐곡선 (out_step 간격)."""
    xy = resample_loop(traj_xy, step)
    for _ in range(iterations):
        nrm = loop_normals(xy)
        shift = np.zeros(len(xy))
        for k, (p, n) in enumerate(zip(xy, nrm)):
            dl = wall_distance(img, origin, res, p, n, max_side)
            dr = wall_distance(img, origin, res, p, -n, max_side)
            if dl is not None and dr is not None:
                shift[k] = (dl - dr) / 2
        xy = xy + nrm * shift[:, None]
        xy = smooth_loop(resample_loop(xy, step), smooth_m / step)
    return resample_loop(xy, out_step)


def push_from_walls(xy, clear, origin, res, target, iters=60, smooth_pts=2.0):
    """여유가 target보다 작은 점만 clearance 증가 방향(벽 반대)으로 민다.
    위치가 아니라 '미는 양'만 주변 점과 평활하므로 여유가 충분한 구간은 그대로 남는다
    (전체 위치 평활은 폐곡선을 수축시켜 모든 코너를 안쪽으로 당긴다)."""
    gy, gx = np.gradient(clear, res)
    xy = np.asarray(xy, float).copy()
    for _ in range(iters):
        ij = world_to_grid(xy, origin, res)
        ij[:, 0] = np.clip(ij[:, 0], 0, clear.shape[0] - 1); ij[:, 1] = np.clip(ij[:, 1], 0, clear.shape[1] - 1)
        c = clear[ij[:, 0], ij[:, 1]]
        low = c < target
        if not low.any():
            break
        g = np.c_[gx[ij[:, 0], ij[:, 1]], gy[ij[:, 0], ij[:, 1]]]
        g /= np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
        d = np.zeros_like(xy)
        d[low] = g[low] * np.minimum(target - c[low] + res / 2, res)[:, None]
        d = np.c_[ndimage.gaussian_filter1d(d[:, 0], smooth_pts, mode='wrap'),
                  ndimage.gaussian_filter1d(d[:, 1], smooth_pts, mode='wrap')]
        # 평활로 줄어든 최대 이동량을 원래 크기로 복원
        peak = np.abs(d).max()
        if peak > 0:
            d *= min(res, np.linalg.norm(g[low], axis=1).max() * res) / peak
        xy += d
    return xy


def headings_and_curvature(xy):
    d1 = (np.roll(xy, -1, 0) - np.roll(xy, 1, 0)) / 2
    d2 = np.roll(xy, -1, 0) - 2 * xy + np.roll(xy, 1, 0)
    yaw = np.arctan2(d1[:, 1], d1[:, 0])
    k = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-12)
    return yaw, k


def check_clearance(xy, clear, origin, res, required, sample=0.01):
    """폐곡선의 모든 선분을 sample 간격으로 검사. 반환 (통과, 최소 여유[m], 최소 지점 xy, 미달 비율)."""
    closed = np.vstack([xy, xy[:1]])
    pts = []
    for a, b in zip(closed[:-1], closed[1:]):
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / sample)) + 1)
        pts.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
    pts = np.vstack(pts)
    ij = world_to_grid(pts, origin, res)
    inside = (ij[:, 0] >= 0) & (ij[:, 0] < clear.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < clear.shape[1])
    c = np.zeros(len(pts)); c[inside] = clear[ij[inside, 0], ij[inside, 1]]
    k = int(np.argmin(c))
    return bool(c.min() >= required), float(c.min()), pts[k], float(np.mean(c < required))
