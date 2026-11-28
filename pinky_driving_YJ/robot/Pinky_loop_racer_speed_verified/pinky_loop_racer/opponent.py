"""Opponent robot from the lidar alone (solo race: no shared pose, no communication).

Pure numpy, no ROS, no OpenCV: runs on the Pi inside the planner cycle.

1. segments(): split the scan (in ray order) into continuous pieces. A piece that is
   small (3..22 cm) and stands in FRONT of what is around it on both sides (range
   jumps farther, or no return) is a candidate object. Walls are long continuous
   pieces; a wall fragment cut by an occlusion edge has a nearer neighbour on one
   side, so it is rejected by the foreground test.
2. OpponentTracker: follows candidates in the odometry frame. A candidate that keeps
   moving (> min_speed over ~0.6 s) is the opponent robot. A static candidate is an
   ordinary obstacle and stays the planner's job. An optional hint list (PC YOLO
   /vision/opponent forward/lateral) confirms a track at once.
3. inflation(): extra points around the opponent so the planner keeps robot_gap
   (5 cm) to it instead of the wall clearance (1 cm). Points that would already
   touch our own padded body are dropped, so a close opponent never freezes us.
"""
from collections import deque
from dataclasses import dataclass, field
import math
import numpy as np
from .geometry import transform, inverse


@dataclass
class Candidate:
    points: np.ndarray          # (k,2) base frame
    center: np.ndarray          # (2,) base frame, centroid of the seen face
    extent: float               # longest chord of the seen face [m]


def segments(obs, break_dr=.04, break_xy=.045, min_size=.03, max_size=.22, min_points=3,
             fg_margin=.02, max_range=1.6):
    """Foreground small segments of the current scan, base frame."""
    scan = obs.scan
    raw = np.asarray(scan.ranges, float)
    n = len(raw)
    ok = obs.valid & np.isfinite(raw) & (raw >= scan.range_min) & (raw <= min(scan.range_max, 3.))
    idx = np.flatnonzero(ok)
    if len(idx) < min_points:
        return []
    cyclic = abs(abs(scan.angle_increment) * n - 2 * math.pi) < abs(scan.angle_increment) * 1.2

    def breaks(ii):
        rr = raw[ii]
        aa = scan.angle_min + ii * scan.angle_increment
        pp = transform(np.column_stack((rr * np.cos(aa), rr * np.sin(aa))), obs.mount)
        # Break between consecutive returns: missing rays, a range jump or a spatial jump.
        jj = (np.diff(ii) % n > 2) | (np.abs(np.diff(rr)) > break_dr) | \
            (np.linalg.norm(np.diff(pp, axis=0), axis=1) > break_xy)
        return rr, pp, jj

    r, pts, jump = breaks(idx)
    if cyclic and jump.any():
        # A 360 deg scan has no natural start: begin right after a break so an
        # object straddling ray 0 (straight ahead with the 180 deg mounted lidar)
        # stays one piece.
        wrap_jump = breaks(np.array([idx[-1], idx[0]]))[2][0]
        if not wrap_jump:
            k = int(np.flatnonzero(jump)[-1]) + 1
            idx = np.roll(idx, -k)
            r, pts, jump = breaks(idx)
    cuts = np.concatenate(([0], np.flatnonzero(jump) + 1, [len(idx)]))

    def farther(ray, edge_r):
        """Neighbouring ray is behind the edge (or has no return at all)."""
        v = raw[ray % n]
        if np.isposinf(v) or np.isnan(v) or v > scan.range_max:
            return True
        if v < scan.range_min:
            return False
        return v > edge_r + fg_margin

    out = []
    for s, e in zip(cuts[:-1], cuts[1:]):
        if e - s < min_points:
            continue
        # Split a continuous piece at sharp corners too: an opponent driving next to
        # a wall joins it in one piece (its rear face meets the wall within 1-4 cm).
        pieces = [(a, b, False, False) for a, b in _corner_split(pts, s, e)]
        if len(pieces) > 1:
            pieces = [(a, b, a != s, b != e) for a, b, _, _ in pieces]
        def across(a, b):
            d = pts[b - 1] - pts[a]
            return abs(d[1]) > 1.2 * abs(d[0])

        def accept(i, j):
            """Pieces i..j (inclusive) as one object, or None."""
            a, b = pieces[i][0], pieces[j][1]
            touch_a, touch_b = pieces[i][2], pieces[j][3]
            if b - a < min_points:
                return None
            seg = pts[a:b]
            ext = float(np.max(np.linalg.norm(seg - seg[0], axis=1)))
            ext = max(ext, float(np.linalg.norm(seg[-1] - seg[0])))
            if not min_size <= ext <= max_size:
                return None
            c = seg.mean(axis=0)
            if math.hypot(*c) > max_range:
                return None
            fa = not touch_a and farther(idx[a] - 1, r[a])
            fb = not touch_b and farther(idx[b - 1] + 1, r[b - 1])
            if not (fa and fb):
                # One side free, the other a corner into a wall (robot driving next
                # to a wall): needs a face across the track (its rear/front), so an
                # occlusion-cut wall piece along the track is never taken. Motion
                # still decides whether it is the opponent.
                face = any(across(pieces[q][0], pieces[q][1]) for q in range(i, j + 1)
                           if pieces[q][1] - pieces[q][0] >= min_points)
                if not (face and ((fa and touch_b) or (fb and touch_a))):
                    return None
            return Candidate(seg, c, ext)

        i = 0
        while i < len(pieces):
            got = None
            for j in (i + 1, i):            # an L (side + rear face) first, then one piece
                if j < len(pieces):
                    got = accept(i, j)
                    if got is not None:
                        out.append(got)
                        i = j + 1
                        break
            if got is None:
                i += 1
    return out


def _corner_split(pts, s, e, turn_deg=50., span=.015):
    """[(start, end)] sub-ranges of pts[s:e] split where the outline turns sharply."""
    seg = pts[s:e]
    m = len(seg)
    if m < 7:
        return [(s, e)]
    step = float(np.median(np.linalg.norm(np.diff(seg, axis=0), axis=1)))
    k = max(2, int(math.ceil(span / max(step, 1e-4))))
    if m < 2 * k + 3:
        return [(s, e)]
    a = seg[k:m - k] - seg[:m - 2 * k]
    b = seg[2 * k:] - seg[k:m - k]
    cos = np.sum(a * b, axis=1) / np.maximum(np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1), 1e-12)
    turn = np.degrees(np.arccos(np.clip(cos, -1, 1)))
    cuts = []
    i = 0
    while i < len(turn):
        if turn[i] > turn_deg:
            j = i
            while j + 1 < len(turn) and turn[j + 1] > turn_deg:
                j += 1
            best = i + int(np.argmax(turn[i:j + 1]))
            cuts.append(s + best + k)
            i = j + 1
        else:
            i += 1
    bounds = [s] + cuts + [e]
    return [(bounds[q], bounds[q + 1]) for q in range(len(bounds) - 1)]


@dataclass
class Track:
    id: int
    pos: np.ndarray                     # odom frame (2,), centroid of the seen face
    last_t: float
    first_t: float
    points: np.ndarray                  # last seen face, odom frame
    hist: deque = field(default_factory=lambda: deque(maxlen=12))
    vel: np.ndarray = field(default_factory=lambda: np.zeros(2))   # odom frame [m/s]
    moving_since: float = None
    confirmed: bool = False
    seen: bool = True                   # seen in the latest scan (False: coasting)


class OpponentTracker:
    def __init__(self, gate=.12, coast=.6, window=.7, min_speed=.05, confirm_time=.8, max_tracks=6,
                 vision_only=False):
        # vision_only: lidar motion alone never confirms (wall-board ends looked like a
        # moving robot in corners); only a PC YOLO hint does.
        self.vision_only = vision_only
        self.gate, self.coast, self.window = gate, coast, window
        self.min_speed, self.confirm_time, self.max_tracks = min_speed, confirm_time, max_tracks
        self.tracks = []
        self._next = 1

    def reset(self):
        self.tracks = []

    def _velocity(self, tr):
        h = [p for p in tr.hist if tr.last_t - p[0] <= self.window]
        if len(h) < 4:
            return None
        t = np.array([p[0] for p in h])
        if np.ptp(t) < .3:
            return None
        xy = np.array([p[1] for p in h])
        A = np.column_stack((t - t[0], np.ones(len(t))))
        sol, *_ = np.linalg.lstsq(A, xy, rcond=None)
        return sol[0]

    def update(self, cands, pose, t, hints=()):
        """cands: Candidate list (base frame), pose: odom pose (x,y,yaw) of the robot."""
        pose = np.asarray(pose, float)
        free = list(range(len(cands)))
        world = [transform(c.center[None], pose)[0] for c in cands]
        for tr in sorted(self.tracks, key=lambda x: not x.confirmed):
            dt = max(0., t - tr.last_t)
            pred = tr.pos + tr.vel * dt
            best, bd = None, self.gate + .3 * dt
            for i in free:
                d = float(np.linalg.norm(world[i] - pred))
                if d < bd:
                    best, bd = i, d
            if best is None:
                tr.seen = False
                continue
            free.remove(best)
            tr.pos, tr.last_t, tr.points, tr.seen = world[best], t, transform(cands[best].points, pose), True
            tr.hist.append((t, tr.pos.copy()))
            v = self._velocity(tr)
            if v is not None:
                tr.vel = v
            if float(np.linalg.norm(tr.vel)) > self.min_speed:
                if tr.moving_since is None:
                    tr.moving_since = t
                if t - tr.moving_since >= self.confirm_time and not self.vision_only:
                    tr.confirmed = True
            else:
                tr.moving_since = None
        for i in free:
            tr = Track(self._next, world[i], t, t, transform(cands[i].points, pose))
            tr.hist.append((t, tr.pos.copy()))
            self._next += 1
            self.tracks.append(tr)
        # Coast unseen tracks with their velocity; drop them after `coast` seconds.
        keep = []
        for tr in self.tracks:
            if tr.last_t < t and t - tr.last_t > self.coast:
                continue
            keep.append(tr)
        self.tracks = sorted(keep, key=lambda x: (not x.confirmed, -x.last_t))[:self.max_tracks]
        # External confirmation (PC YOLO + lidar): forward/lateral in base frame.
        for h in hints:
            w = transform(np.asarray(h, float)[None], pose)[0]
            for tr in self.tracks:
                if tr.seen and float(np.linalg.norm(tr.pos - w)) < .15:
                    tr.confirmed = True
        return self.opponent(pose, t)

    def track_age(self, tid, t):
        """Seconds this track has been followed (0 if unknown): its speed is only
        meaningful after about `window` seconds of history."""
        tr = next((x for x in self.tracks if x.id == tid), None)
        return 0. if tr is None else max(0., t - tr.first_t)

    def opponent(self, pose, t):
        """Nearest confirmed track as an Opponent in the base frame, or None."""
        best = None
        for tr in self.tracks:
            if not tr.confirmed:
                continue
            dt = max(0., t - tr.last_t)
            world = tr.pos + tr.vel * dt
            c = inverse(world[None], pose)[0]
            d = math.hypot(*c)
            if best is None or d < best[0]:
                best = (d, tr, c, dt)
        if best is None:
            return None
        _, tr, c, dt = best
        yaw = float(pose[2])
        cs, sn = math.cos(yaw), math.sin(yaw)
        vb = np.array([cs * tr.vel[0] + sn * tr.vel[1], -sn * tr.vel[0] + cs * tr.vel[1]])
        pts = inverse(tr.points + tr.vel * dt, pose)
        return Opponent(center=c, vel=vb, points=pts, seen=tr.seen, age=dt, track=tr.id)


@dataclass
class Opponent:
    center: np.ndarray      # seen-face centroid, base frame
    vel: np.ndarray         # ground velocity expressed in our base frame
    points: np.ndarray      # seen face, base frame
    seen: bool
    age: float
    track: int

    @property
    def speed(self):
        """Ground speed along our heading (what matters for following)."""
        return float(self.vel[0])

    def footprint(self, length=.125, width=.12):
        """Estimated body rectangle (4 corners, base frame). The hidden part lies
        behind the seen face, along the line of sight; heading = its motion."""
        c = self.center
        u = c / max(math.hypot(*c), 1e-6)
        heading = math.atan2(self.vel[1], self.vel[0]) if math.hypot(*self.vel) > .05 else 0.
        # Depth of the hidden half: along the line of sight, half the body.
        center = c + u * .5 * min(length, width)
        ch, sh = math.cos(heading), math.sin(heading)
        hx, hy = length / 2, width / 2
        corners = np.array([[hx, hy], [hx, -hy], [-hx, -hy], [-hx, hy]])
        R = np.array([[ch, -sh], [sh, ch]])
        return corners @ R.T + center

    def extents(self, length=.125, width=.12):
        """(rear_x, front_x, y_min, y_max) of seen face + estimated body, base frame."""
        allp = np.vstack((self.points, self.footprint(length, width)))
        return (float(self.points[:, 0].min()), float(allp[:, 0].max()),
                float(allp[:, 1].min()), float(allp[:, 1].max()))


def inflation(opp, cfg, extra, step=.02, length=.125, width=.12):
    """Points around the opponent so the planner keeps `extra` more than the wall
    clearance to it. Points already within our own padded body are dropped."""
    if opp is None or extra <= 0:
        return np.zeros((0, 2))
    fp = opp.footprint(length, width)
    ring = []
    # Inflated body perimeter.
    for i in range(4):
        a, b = fp[i], fp[(i + 1) % 4]
        k = max(2, int(math.ceil(np.linalg.norm(b - a) / step)))
        ring.append(a + (b - a) * np.linspace(0, 1, k, endpoint=False)[:, None])
    perim = np.vstack(ring)
    cen = fp.mean(axis=0)
    out = perim + (perim - cen) / np.maximum(np.linalg.norm(perim - cen, axis=1)[:, None], 1e-6) * extra
    # Ring around the measured face (sub-sampled).
    face = opp.points[np.linspace(0, len(opp.points) - 1, min(6, len(opp.points))).astype(int)]
    ang = np.linspace(0, 2 * math.pi, 8, endpoint=False)
    dirs = np.column_stack((np.cos(ang), np.sin(ang))) * extra
    out = np.vstack((out, (face[:, None, :] + dirs[None]).reshape(-1, 2)))
    # Never put a virtual point where it would already hit our own body (+ pad):
    # that would only freeze us next to the opponent.
    d = body_distance_each(out, cfg)
    return out[d > cfg.clearance + .012]


def body_distance_each(points, cfg):
    """Clearance of each point to our body at the origin (negative: inside)."""
    p = np.asarray(points, float)
    if len(p) == 0:
        return np.zeros(0)
    x, y = p[:, 0], p[:, 1]
    ox = np.maximum(np.maximum(-cfg.rear - x, x - cfg.front), 0)
    oy = np.maximum(np.abs(y) - cfg.width / 2, 0)
    d = np.hypot(ox, oy)
    inside = (ox == 0) & (oy == 0)
    d[inside] = -1e-6
    return d
