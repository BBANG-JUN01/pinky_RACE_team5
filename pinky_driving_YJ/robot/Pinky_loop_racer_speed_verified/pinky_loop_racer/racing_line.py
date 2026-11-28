"""Racing line + overtaking line from OUR OWN lap records (no SLAM map needed).

The user's SLAM maps kept breaking on this hardware, so nothing here reads a map.
The track model is the last accepted lap of the racer itself: every record has the
pose (gate frame) and the measured free distance to the left / right wall from the
lidar. From that:

  TrackModel        arc length s, left normal, corridor bounds per record, and the
                    racing line as a lateral offset from the recorded path.
  racing line       full minimum-curvature line inside the corridor (line.optimize
                    with a large step), computed once from the driven lap; wall
                    clearance 1 cm + racing_line_margin.
  OpponentLine      the other robot keeps to its own line (it does not react to
                    us), so we learn its lateral position along s from what our
                    lidar sees, lap after lap, and predict where it will be.
  OvertakePlanner   "racing algorithm": look ahead over the whole pass (distance
                    from the speed difference), and only commit when, for every
                    point of it, a line beside the opponent's predicted line keeps
                    robot_gap (5 cm) to it and 1 cm to the wall. That line hugs the
                    racing line where the racing line already clears the opponent,
                    so it is the racing line, shifted only where needed (overtaking
                    line). Straights or corners: only the measured room decides.
                    Not possible yet -> follow at a safe gap and keep checking.

Pure numpy, no ROS: shared by the solo race (opponent from the lidar) and the
two-robot version (opponent from a shared pose). The planner and guard keep all
their collision checks; this only moves the guide point.
"""
from dataclasses import dataclass, field
import math
import numpy as np
from types import SimpleNamespace
from . import line as line_opt

OPP_LEN, OPP_WIDTH = .125, .12


def _left_normals(xy):
    t = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
    t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
    return np.column_stack((-t[:, 1], t[:, 0]))


def racing_line(records, cfg, step=.30, margin=None):
    """Minimum-curvature line inside the measured corridor of a lap.
    records: dicts with pose, left, right. Returns (poses (N,3), info)."""
    poses = np.array([r['pose'] for r in records], float)
    left = [float(r['left']) for r in records]
    right = [float(r['right']) for r in records]
    c = SimpleNamespace(width=cfg.width, clearance=cfg.clearance,
                        line_margin=cfg.racing_line_margin if margin is None else margin)
    return line_opt.optimize(poses, left, right, c, step)


class TrackModel:
    def __init__(self, records, cfg, line=None):
        self.cfg = cfg
        self.xy = np.array([r['pose'][:2] for r in records], float)
        n = len(self.xy)
        self.n = n
        self.normal = _left_normals(self.xy)
        seg = np.linalg.norm(np.roll(self.xy, -1, axis=0) - self.xy, axis=1)
        self.s = np.concatenate(([0.], np.cumsum(seg)[:-1]))
        self.length = float(np.sum(seg))
        L = np.array([min(float(r.get('left') or .0), .6) for r in records])
        R = np.array([min(float(r.get('right') or .0), .6) for r in records])
        # Conservative: narrowest over +-10 cm (as line.py).
        k = max(1, int(round(.10 / max(self.length / n, 1e-3))))
        self.left = np.min(np.stack([np.roll(L, j) for j in range(-k, k + 1)]), axis=0)
        self.right = np.min(np.stack([np.roll(R, j) for j in range(-k, k + 1)]), axis=0)
        if line is not None:
            ln = np.asarray(line, float)[:, :2]
            self.line_d = np.sum((ln - self.xy) * self.normal, axis=1)
        else:
            self.line_d = np.zeros(n)
        hd = np.array([r['pose'][2] for r in records], float)
        turn = np.abs(np.angle(np.exp(1j * (np.roll(hd, -1) - hd))))
        self.curv = turn / np.maximum(seg, 1e-3)            # |heading change| per metre

    def project(self, xy, hint=None, window=60):
        """(index, s, d) of a gate-frame point; d = left offset from the record path."""
        xy = np.asarray(xy, float)
        if hint is None:
            ids = np.arange(self.n)
        else:
            ids = (int(hint) + np.arange(-window, window + 1)) % self.n
        d2 = np.sum((self.xy[ids] - xy) ** 2, axis=1)
        i = int(ids[int(np.argmin(d2))])
        rel = xy - self.xy[i]
        t = np.array([self.normal[i][1], -self.normal[i][0]])
        s = (self.s[i] + float(rel @ t)) % self.length
        return i, s, float(rel @ self.normal[i])

    def bounds(self, i, extra=0.):
        """Allowed centre offsets d at record i (our half width + wall clearance)."""
        half = self.cfg.width / 2 + self.cfg.clearance + extra
        return -(self.right[i] - half), self.left[i] - half

    def index_at(self, s):
        s = s % self.length
        return int(np.searchsorted(self.s, s, side='right') - 1) % self.n

    def ahead(self, s0, dist, step=.04):
        """Record indices from s0 forward over dist (sampled every `step` m)."""
        return [self.index_at(s0 + q) for q in np.arange(0., max(dist, step), step)]

    def ds(self, a, b):
        """Forward arc distance from s=a to s=b (0..length)."""
        return (b - a) % self.length

    def signed_ds(self, a, b):
        d = (b - a) % self.length
        return d - self.length if d > self.length / 2 else d


class OpponentLine:
    """Learned lateral position of the opponent along our track (it drives its own line)."""

    def __init__(self, length, bin_m=.05, alpha=.3):
        self.length = length
        self.bin = bin_m
        self.alpha = alpha
        nb = max(1, int(math.ceil(length / bin_m)))
        self.d = np.full(nb, np.nan)

    def observe(self, s, d):
        b = int(s / self.bin) % len(self.d)
        self.d[b] = d if not np.isfinite(self.d[b]) else (1 - self.alpha) * self.d[b] + self.alpha * d

    def predict(self, s, now_s, now_d):
        """Opponent offset at s: learned line there, else its current offset."""
        b = int(s / self.bin) % len(self.d)
        v = self.d[b]
        return float(v) if np.isfinite(v) else float(now_d)


@dataclass
class RacePlan:
    state: str = 'NONE'          # NONE / FOLLOW / OVERTAKE / ABORT
    reason: str = ''
    side: int = 0
    offset: float = 0.           # lateral offset to ADD to the racing line at the guide point [m]
    cap: float = 1.
    weight: float = .3
    info: dict = field(default_factory=dict)


class OvertakePlanner:
    def __init__(self, cfg):
        self.cfg = cfg
        self.state, self.side = 'NONE', 0
        self.abort_t = -1e9
        self.offset = 0.
        self.passes = 0
        self.memory = None

    def reset(self):
        self.state, self.side, self.offset = 'NONE', 0, 0.

    def sep(self):
        c = self.cfg
        return c.width / 2 + c.robot_gap + OPP_WIDTH / 2            # centre-to-centre beside it

    def _follow_cap(self, gap, v_opp):
        c = self.cfg
        if gap < c.follow_emergency_gap:
            return 0.
        return max(0., v_opp + c.follow_gain * (gap - c.follow_gap - v_opp * c.follow_time_gap))

    def _target_d(self, track, i, side, d_opp):
        """Our wanted offset at record i: the racing line if it already clears the
        opponent by robot_gap on `side`, else just beside it."""
        rl = track.line_d[i]
        need = d_opp + side * self.sep()
        return max(rl, need) if side > 0 else min(rl, need)

    def _feasible(self, track, ids, side, opp_d_of, corner_extra):
        for i in ids:
            lo, hi = track.bounds(i, corner_extra if track.curv[i] > self.cfg.corner_curvature else 0.)
            want = self._target_d(track, i, side, opp_d_of(i))
            if not lo - 1e-9 <= want <= hi + 1e-9:
                return False
        return True

    def update(self, track, ego, opp, cap, allow, t, guide_s, dt=.1):
        """ego: (i, s, d) ours; opp: dict(i, s, d, v) centre in track coords, or None.
        guide_s: arc position of the planner's guide point (where the offset applies)."""
        c = self.cfg
        if self.memory is None or abs(self.memory.length - track.length) > .05:
            self.memory = OpponentLine(track.length)
        p = RacePlan(cap=cap, weight=c.line_weight)
        if opp is None:
            if self.state == 'OVERTAKE':
                self.passes += 1
            self.state, self.side = 'NONE', 0
            p.state, p.reason = 'NONE', 'NO_OPPONENT'
            return self._ramp(p, 0., dt, track)
        self.memory.observe(opp['s'], opp['d'])
        rel = track.signed_ds(ego[1], opp['s'])                    # + = opponent ahead (centres)
        gap = rel - c.front - OPP_LEN / 2                          # our nose to its tail (approx.)
        v_opp = max(0., float(opp['v']))
        lat = abs(opp['d'] - ego[2])
        in_lane = lat < self.sep()
        opp_d_of = lambda i: self.memory.predict(track.s[i], opp['s'], opp['d'])  # noqa: E731
        passed = rel < -(c.rear + OPP_LEN / 2 + c.overtake_merge_clear)
        p.info = dict(gap=round(gap, 3), rel_s=round(rel, 3), opp_d=round(opp['d'], 3), ego_d=round(ego[2], 3),
                      opp_speed=round(v_opp, 3), in_lane=bool(in_lane))
        follow = self._follow_cap(gap, v_opp)
        # Pass window: from us to a merge point beyond the opponent, at our speed.
        rel_speed = cap - v_opp
        fast_enough = rel_speed >= c.overtake_min_rel_speed
        if fast_enough:
            need_rel = max(0., gap) + OPP_LEN + c.front + c.rear + c.overtake_merge_clear
            window = min(c.overtake_max_window_m, cap * need_rel / rel_speed + .2)
        else:
            window = c.overtake_max_window_m
        # Room is needed only where we are beside it: from its tail (minus our nose)
        # to the end of the pass. Behind it we just move over.
        side_from = opp['s'] - OPP_LEN / 2 - c.front
        span = max(.05, track.ds(side_from, ego[1] + window)) if track.ds(ego[1], side_from) < track.length / 2 else window
        ids = track.ahead(side_from, span)
        corner_extra = c.corner_overtake_margin

        if self.state == 'OVERTAKE':
            if passed:
                self.passes += 1
                self.state, self.side = 'NONE', 0
                p.state, p.reason = 'NONE', 'PASSED'
                return self._ramp(p, 0., dt, track)
            # Remaining part of the pass must still fit.
            # (behind its tail we only move over: check from there, as at the start)
            start = side_from if track.signed_ds(ego[1], side_from) > 0 else ego[1]
            end = ego[1] + max(.3, rel + OPP_LEN + c.rear + c.overtake_merge_clear)
            rem = track.ahead(start, max(.05, track.ds(start, end)))
            if allow and self._feasible(track, rem, self.side, opp_d_of, corner_extra - .01):
                return self._overtake(p, track, guide_s, opp_d_of, cap, dt, 'OVERTAKING', ego, opp, gap, follow)
            self.state, self.abort_t = 'ABORT', t
            p.reason = 'ABORT_' + ('NOT_ALLOWED' if not allow else 'NO_ROOM')
        if self.state == 'ABORT':
            if gap > c.follow_gap or passed:
                self.state, self.side = ('NONE' if passed else 'FOLLOW'), 0
            else:
                # Beside it and the room is gone: drop back behind it on our side.
                p.state = 'ABORT'
                p.cap = min(cap, max(0., v_opp - .03))
                p.reason = p.reason or 'ABORT_DROP_BACK'
                tgt = self._target_d(track, track.index_at(guide_s), self.side, opp_d_of(track.index_at(guide_s)))
                return self._ramp(p, tgt - track.line_d[track.index_at(guide_s)], dt, track)

        if rel < 0 or not in_lane or gap > c.overtake_lookahead_m:
            self.state = 'NONE'
            p.state, p.reason = 'NONE', ('OPPONENT_NOT_AHEAD' if rel < 0 or not in_lane else 'FAR')
            return self._ramp(p, 0., dt, track)

        # Opponent ahead in our lane: overtake where the whole pass fits, else follow.
        sides = []
        for side in (1, -1):
            if self._feasible(track, ids, side, opp_d_of, corner_extra):
                # Prefer the side closer to the racing line (less detour).
                cost = float(np.mean([abs(self._target_d(track, i, side, opp_d_of(i)) - track.line_d[i]) for i in ids]))
                sides.append((cost, side))
        corner_now = any(track.curv[i] > c.corner_curvature for i in ids)
        retry = t - self.abort_t < c.overtake_retry_s
        want = (allow and c.overtake and fast_enough and sides and not retry
                and gap <= c.overtake_commit and (c.corner_overtake or not corner_now))
        p.info.update(window_m=round(window, 2), sides=[s for _, s in sorted(sides)], corner=bool(corner_now))
        if want:
            self.state, self.side = 'OVERTAKE', min(sides)[1]
            return self._overtake(p, track, guide_s, opp_d_of, cap, dt,
                                  'START_' + ('CORNER' if corner_now else 'STRAIGHT'), ego, opp, gap, follow)
        self.state = 'FOLLOW'
        p.state, p.cap = 'FOLLOW', min(cap, follow)
        why = [w for w, bad in (('NOT_ALLOWED', not allow), ('OVERTAKE_OFF', not c.overtake),
                                ('NOT_FASTER', not fast_enough), ('NO_ROOM_AHEAD', not sides),
                                ('RETRY_WAIT', retry), ('FAR', gap > c.overtake_commit),
                                ('CORNER', corner_now and not c.corner_overtake)) if bad]
        p.reason = 'FOLLOW_' + '_'.join(why or ['HOLD'])
        return self._ramp(p, 0., dt, track)

    def _overtake(self, p, track, guide_s, opp_d_of, cap, dt, reason, ego, opp, gap, follow):
        c = self.cfg
        i = track.index_at(guide_s)
        tgt = self._target_d(track, i, self.side, opp_d_of(i))
        # Keep the offset inside the corridor from where we are to the guide point
        # (the guide leads us by ~22 cm: a narrower part under us must not be cut).
        lo, hi = -1e9, 1e9
        for j in track.ahead(ego[1], max(.04, track.ds(ego[1], guide_s)) + .04):
            a, b = track.bounds(j)
            lo, hi = max(lo, a), min(hi, b)        # we steer to the guide's absolute offset
        tgt = min(max(tgt, lo), hi) if lo <= hi else track.line_d[i]
        p.state, p.side = 'OVERTAKE', self.side
        corner = track.curv[i] > c.corner_curvature
        p.cap = min(cap, c.corner_overtake_speed) if corner else cap
        p.weight = c.overtake_guide_weight
        p.reason = reason + ('_LEFT' if self.side > 0 else '_RIGHT')
        # Not yet beside it with robot_gap: do not close in until we have moved over
        # (fast DRS approaches would otherwise reach it before the lateral move ends).
        if abs(ego[2] - opp['d']) < self.sep() - .003 and gap < c.follow_gap + .08:
            p.cap = min(p.cap, max(follow, opp['v']))
            p.reason += '_MOVING_OVER'
        return self._ramp(p, tgt - track.line_d[i], dt, track)

    def _ramp(self, p, offset, dt, track):
        """Smooth switch between racing line and overtaking line (lateral slew)."""
        c = self.cfg
        step = c.overtake_lateral_rate * dt
        self.offset += float(np.clip(offset - self.offset, -step, step))
        p.offset = self.offset
        p.info['offset'] = round(self.offset, 3)
        p.info['passes'] = self.passes
        return p
