"""Per-lap racing-line improvement inside the measured corridor.

From the last accepted lap (poses + measured free space left/right of the
robot), find lateral offsets that reduce the line's curvature (sum of squared
second differences, a minimum-curvature line), limited to `step` metres per lap
and to `margin` beyond the robot's half width from either wall. The result is
only a guide for the planner; every command is still collision/visibility
checked against the live scan.
"""
import math
import numpy as np


def _resample(xy, n_step):
    seg = np.linalg.norm(np.diff(np.vstack((xy, xy[:1])), axis=0), axis=1)
    s = np.concatenate(([0.], np.cumsum(seg)))
    total = s[-1]; m = max(12, int(total / n_step))
    q = np.linspace(0, total, m, endpoint=False)
    closed = np.vstack((xy, xy[:1]))
    return np.column_stack((np.interp(q, s, closed[:, 0]), np.interp(q, s, closed[:, 1]))), q, s[:-1], total


def _normals(p):
    t = np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)
    t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
    return np.column_stack((-t[:, 1], t[:, 0]))          # left normal


def curvature_cost(xy):
    d2 = np.roll(xy, -1, axis=0) - 2 * xy + np.roll(xy, 1, axis=0)
    return float(np.sum(d2 * d2))


def _d2(x):
    return np.roll(x, -1, axis=0) - 2 * x + np.roll(x, 1, axis=0)


def _solve(Q, N, lo, hi, iters=600, mu=1e-6):
    """min ||D2 (Q + a N)||^2 + mu ||a||^2  s.t. lo <= a <= hi  (cyclic second differences).
    Accelerated projected gradient (FISTA); only vector ops, no Python inner loops."""
    L = 2 * 16. + 2 * mu                      # ||D2||^2 <= 16
    a = np.clip(np.zeros(len(Q)), lo, hi); y = a.copy(); t = 1.
    for _ in range(iters):
        X = Q + y[:, None] * N
        g = 2 * np.sum(_d2(_d2(X)) * N, axis=1) + 2 * mu * y
        a_new = np.clip(y - g / L, lo, hi)
        t_new = (1 + math.sqrt(1 + 4 * t * t)) / 2
        y = a_new + ((t - 1) / t_new) * (a_new - a); a, t = a_new, t_new
    return a


def optimize(poses, left, right, cfg, step, ds=.04):
    """poses: (N,3) closed lap; left/right: free distance from robot centre to walls.
    Returns (new_poses (N,3), info)."""
    poses = np.asarray(poses, float); xy = poses[:, :2]
    keep = np.concatenate(([True], np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-3))
    idx = np.flatnonzero(keep); xy_u = xy[idx]
    L = np.minimum(np.asarray(left, float)[idx], .6); R = np.minimum(np.asarray(right, float)[idx], .6)
    if len(xy_u) < 12 or step <= 0: return poses.copy(), dict(changed=False, reason='TOO_SHORT_OR_DISABLED')
    Q, q, s_u, total = _resample(xy_u, ds)
    closed_s = np.concatenate((s_u, [total]))
    Lq = np.interp(q, closed_s, np.concatenate((L, L[:1]))); Rq = np.interp(q, closed_s, np.concatenate((R, R[:1])))
    k = max(1, int(round(.10 / ds)))                      # conservative: min over +-10 cm
    Lq = np.min(np.stack([np.roll(Lq, j) for j in range(-k, k + 1)]), axis=0)
    Rq = np.min(np.stack([np.roll(Rq, j) for j in range(-k, k + 1)]), axis=0)
    half = cfg.width / 2 + cfg.clearance + cfg.line_margin
    lo, hi = -(Rq - half), (Lq - half)
    narrow = lo > hi
    mid = (lo + hi) / 2; lo = np.where(narrow, mid, lo); hi = np.where(narrow, mid, hi)
    lo_b = np.clip(lo, -step, step); hi_b = np.clip(hi, -step, step)
    hi_b = np.maximum(hi_b, lo_b + 1e-6)
    N = _normals(Q)
    a = _solve(Q, N, lo_b, hi_b)
    # Back to the original record indices.
    s_all = np.interp(np.arange(len(poses)), idx, s_u)
    a_rec = np.interp(s_all, np.concatenate((q, [total])), np.concatenate((a, a[:1])))
    n_rec = _normals(xy)
    new_xy = xy + a_rec[:, None] * n_rec
    t = np.roll(new_xy, -1, axis=0) - np.roll(new_xy, 1, axis=0)
    yaw = np.arctan2(t[:, 1], t[:, 0])
    before, after = curvature_cost(Q), curvature_cost(Q + a[:, None] * N)
    info = dict(changed=bool(np.max(np.abs(a)) > 1e-4), max_shift_m=round(float(np.max(np.abs(a))), 4),
                curvature_before=round(before, 6), curvature_after=round(after, 6),
                narrow_points=int(np.count_nonzero(narrow)), points=len(Q))
    return np.column_stack((new_xy, yaw)), info
