"""Solo race against a robot running someone else's code: follow / overtake / DRS.

Pure Python + numpy (no ROS). Used by node.py when cfg.solo is true. It does not
drive by itself: every cycle it returns
  * a speed cap (follow the opponent instead of hitting it),
  * optionally a guide point beside the opponent (overtake line) and its weight,
  * extra virtual obstacle points around the opponent (5 cm robot gap),
  * drs_ok: opponent close ahead on a straight (DRS may lift 0.15 -> 0.25).
The planner and guard keep every existing collision check; this only shapes the
cap and the line, so a wrong guess makes the robot slower, never unsafe.

Room rule (user numbers): beside the opponent we need
  our width 12 cm + robot gap 5 cm + wall clearance 1 cm = 18 cm
of measured free space between its side and the wall. Main straight (40 cm) has
it; a 30 cm corner usually does not (2*12+5+2*1 = 31 cm), but wider corners
(map median 34 cm) can, so corners are allowed only when the measurement says so,
with an extra margin and a lower speed.
"""
from dataclasses import dataclass
import math
import numpy as np
from .opponent import OpponentTracker, segments, inflation
from .geometry import transform
from .racing_line import TrackModel, OvertakePlanner

OPP_LEN, OPP_WIDTH = .125, .12          # same Pinky hardware assumed for the other team


@dataclass
class Decision:
    cap: float = 1.
    guide: object = None
    weight: float = .2
    state: str = 'NONE'
    reason: str = ''
    drs_ok: bool = False
    extra_hits: object = None
    info: dict = None


class OvertakeManager:
    NONE, FOLLOW, OVERTAKE, ABORT = 'NONE', 'FOLLOW', 'OVERTAKE', 'ABORT'

    def __init__(self, cfg):
        self.cfg = cfg
        self.state = self.NONE
        self.side = 0
        self.since = 0.
        self.passes = 0
        self.abort_t = -1e9

    def reset(self):
        self.state, self.side = self.NONE, 0

    # ------------------------------------------------------------ geometry
    def need(self, corner):
        c = self.cfg
        return c.width + c.robot_gap + c.clearance + (c.corner_overtake_margin if corner else 0.)

    @staticmethod
    def side_room(hits, opp_pts, ext, band_x):
        """Free width between the opponent's left/right side and the wall next to it.
        None when no wall is seen there (unknown = not enough)."""
        rear, front, ylo, yhi = ext
        h = np.asarray(hits)
        if len(h) == 0:
            return None, None
        x0, x1 = rear - band_x, front + band_x
        m = (h[:, 0] >= x0) & (h[:, 0] <= x1)
        if len(opp_pts):
            # Exclude the opponent's own returns.
            d = np.min(np.linalg.norm(h[m][:, None, :] - opp_pts[None, :, :], axis=2), axis=1) if m.any() else np.zeros(0)
            idx = np.flatnonzero(m)
            m[idx[d < .03]] = False
        y = h[m, 1]
        left = y[y > yhi + .005]
        right = y[y < ylo - .005]
        return (float(left.min() - yhi) if len(left) else None,
                float(ylo - right.max()) if len(right) else None)

    # ------------------------------------------------------------ decision
    def update(self, opp, hits, ego_v, cap, allow, corner, t):
        c = self.cfg
        d = Decision(cap=cap, state=self.state, info={})
        if opp is None:
            if self.state == self.OVERTAKE:
                self.passes += 1
            self.state, self.side = self.NONE, 0
            d.state, d.reason = self.NONE, 'NO_OPPONENT'
            return d
        rear, front, ylo, yhi = ext = opp.extents(OPP_LEN, OPP_WIDTH)
        v_opp = max(0., opp.speed)
        half = c.width / 2
        gap = rear - c.front                         # our nose to its rear [m]
        in_lane = ylo < half + c.robot_gap and yhi > -half - c.robot_gap
        ahead = gap > -.005
        behind_us = front < -c.rear - c.overtake_merge_clear
        left, right = self.side_room(hits, opp.points, ext, .08)
        need = self.need(corner)
        d.info = dict(gap=round(gap, 3), opp_speed=round(v_opp, 3), lateral=round(float(opp.center[1]), 3),
                      room_left=None if left is None else round(left, 3),
                      room_right=None if right is None else round(right, 3), need=round(need, 3),
                      corner=bool(corner), seen=opp.seen, track=opp.track)
        # DRS eligibility (user 11-26): the opponent is simply SEEN ahead of us
        # (tracked by our lidar, any distance in range); no time or distance rule.
        d.drs_ok = bool(ahead)

        follow_cap = self._follow_cap(gap, v_opp)

        if self.state == self.OVERTAKE:
            if behind_us:
                self.passes += 1
                self.state, self.side = self.NONE, 0
                d.state, d.reason = self.NONE, 'PASSED'
                return d
            room = left if self.side > 0 else right
            # Hysteresis: abort only clearly below the start requirement.
            if not allow or room is None or room < need - .01:
                self.state = self.ABORT
                self.abort_t = t
                d.reason = 'ABORT_' + ('NOT_ALLOWED' if not allow else 'NO_ROOM')
            else:
                return self._overtake(d, opp, ext, cap, corner, left, right, 'OVERTAKING')
        if self.state == self.ABORT:
            # Drop back behind it on the side we are on, then follow.
            if ahead and gap > c.follow_gap:
                self.state, self.side = self.FOLLOW, 0
            else:
                d.cap = min(cap, max(0., v_opp - .03))
                d.state = self.ABORT
                d.reason = d.reason or 'ABORT_DROP_BACK'
                return d

        if not ahead or not in_lane:
            # Beside us or off our line without an overtake of ours: keep the gap
            # (inflation) but no speed rule.
            self.state = self.NONE
            d.state, d.reason = self.NONE, 'OPPONENT_NOT_AHEAD'
            return d

        # Opponent ahead in our lane.
        possible = min(cap, c.corner_overtake_speed) if corner else cap
        faster = possible - v_opp >= c.overtake_min_rel_speed
        best_side, best_room = 0, None
        for s, room in ((1, left), (-1, right)):
            if room is not None and room >= need and (best_room is None or room > best_room):
                best_side, best_room = s, room
        want = (allow and c.overtake and (c.corner_overtake or not corner) and faster
                and best_side != 0 and gap <= c.overtake_commit and t - self.abort_t >= c.overtake_retry_s)
        if want:
            self.state, self.side, self.since = self.OVERTAKE, best_side, t
            return self._overtake(d, opp, ext, cap, corner, left, right, 'START_' + ('CORNER' if corner else 'STRAIGHT'))
        self.state = self.FOLLOW
        d.cap = min(cap, follow_cap)
        d.state = self.FOLLOW
        why = []
        if not allow:why.append('NOT_ALLOWED')
        if not c.overtake:why.append('OVERTAKE_OFF')
        if corner and not c.corner_overtake:why.append('CORNER')
        if not faster:why.append('NOT_FASTER')
        if best_side == 0:why.append('NO_ROOM')
        if gap > c.overtake_commit:why.append('FAR')
        if t - self.abort_t < c.overtake_retry_s:why.append('RETRY_WAIT')
        d.reason = 'FOLLOW_' + '_'.join(why or ['HOLD'])
        return d

    def _follow_cap(self, gap, v_opp):
        c = self.cfg
        if gap < c.follow_emergency_gap:
            return 0.
        desired = c.follow_gap + v_opp * c.follow_time_gap
        return max(0., v_opp + c.follow_gain * (gap - desired))

    def _overtake(self, d, opp, ext, cap, corner, left, right, reason):
        c = self.cfg
        rear, front, ylo, yhi = ext
        half = c.width / 2
        if self.side > 0:
            y = yhi + c.robot_gap + half + .005
            if left is not None:
                y = min(y, yhi + left - half - c.clearance - .003)
        else:
            y = ylo - c.robot_gap - half - .005
            if right is not None:
                y = max(y, ylo - right + half + c.clearance + .003)
        x = max(front + .12, .22)
        d.guide = np.array([x, y])
        d.weight = c.overtake_guide_weight
        d.cap = min(cap, c.corner_overtake_speed) if corner else cap
        d.state = self.OVERTAKE
        d.reason = reason + ('_LEFT' if self.side > 0 else '_RIGHT')
        return d


class SoloDriver:
    """Tracker + overtake manager + virtual inflation, one call per planner cycle."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.tracker = OpponentTracker(vision_only=cfg.opponent_vision_only)
        self.manager = OvertakeManager(cfg)
        self.planner = OvertakePlanner(cfg)
        self.track = None
        self.track_key = None
        self.last = Decision()

    def reset(self):
        self.tracker.reset()
        self.manager.reset()
        self.planner.reset()

    def step(self, obs, pose, t, ego_v, cap, allow=True, corner=False, hints=(), ref=None):
        """ref (optional): the lap reference being followed, for the racing-line planner:
        dict(records, line, k, local, index, guide) = reference rows, racing line poses
        (or None), guide record index, our pose in the reference frame, current record
        index, and the planner guide point (robot frame). Without ref (first lap, lost
        reference) the local planner places the guide beside the opponent."""
        cands = segments(obs)
        opp = self.tracker.update(cands, pose, t, hints)
        extra = inflation(opp, self.cfg, self.cfg.robot_gap - self.cfg.clearance, length=OPP_LEN, width=OPP_WIDTH)
        stopped = (opp is not None and opp.speed < self.cfg.opponent_stopped_speed
                   and self.tracker.track_age(opp.track, t) >= self.tracker.window)
        if stopped:
            # Field 11-27: a parked Pinky was followed, the overtake aborted (no room) and we
            # ended pinned beside it. A stopped car is an obstacle: no follow cap, no
            # overtake state; keep the 5 cm ring so the planner drives around it.
            self.manager.reset()
            d = Decision(cap=cap, state='NONE', reason='OPPONENT_STOPPED')
            ext = opp.extents(OPP_LEN, OPP_WIDTH)
            half = self.cfg.width / 2
            in_lane = ext[2] < half + self.cfg.robot_gap and ext[3] > -half - self.cfg.robot_gap
            if in_lane and ext[0] - self.cfg.front < self.cfg.opponent_stopped_wait_gap:
                left, right = self.manager.side_room(obs.hits, opp.points, ext, .08)
                if max(left or 0., right or 0.) < self.manager.need(corner):
                    # Field 11-27: blocked by a parked Pinky in a 30 cm corner, the planner
                    # swung toward the wall looking for a way and recovery gave up facing it.
                    # No room to pass: wait behind it (it may move, or be taken away).
                    d.cap, d.reason = 0., 'OPPONENT_STOPPED_WAIT'
            opp = None
        else:
            d = self.manager.update(opp, obs.hits, ego_v, cap, allow, corner, t)
        if d.state == self.manager.NONE and d.reason == 'OPPONENT_NOT_AHEAD':
            # Field test 11-27 (no opponent on track): wall corners seen while turning were
            # tracked as a "moving robot" beside us, and its 5 cm ring boxed the planner in
            # at the corner (recovery limit). Inflate only an opponent we interact with
            # (ahead in our lane, or follow/overtake/abort); one beside us keeps the 1 cm
            # wall margin from its real lidar points.
            extra = extra[:0] if extra is not None and len(extra) else extra
        d.extra_hits = extra
        mode = 'local'
        if ref is not None and not stopped:
            rp = self._racing(ref, opp, cap, allow, t)
            if rp is not None:
                mode = 'racing_line'
                d.state, d.reason, d.cap = rp.state, 'LINE_' + rp.reason, rp.cap
                d.guide, d.weight = None, .2
                if ref.get('guide') is not None and abs(rp.offset) > 1e-4:
                    n = self.track.normal[int(ref['k'])]
                    yaw = float(ref['local'][2])
                    cs, sn = math.cos(yaw), math.sin(yaw)
                    d.guide = np.asarray(ref['guide'], float) + rp.offset * np.array([cs * n[0] + sn * n[1], -sn * n[0] + cs * n[1]])
                    d.weight = rp.weight if rp.state == 'OVERTAKE' else self.cfg.line_weight
                d.info = dict(d.info or {}, **rp.info)
        if mode == 'local':
            self.planner.reset()
        d.info = dict(d.info or {}, mode=mode, candidates=len(cands), virtual_points=int(len(extra)),
                      passes=max(self.manager.passes, self.planner.passes))
        self.last = d
        return d

    def _racing(self, ref, opp, cap, allow, t):
        try:
            line = ref.get('line')
            # The experience edits its line in place (rollback of a bad segment): key on content.
            key = (id(ref['records']), len(ref['records']),
                   None if line is None else hash(np.asarray(line, float).tobytes()))
            if key != self.track_key:
                self.track = TrackModel(ref['records'], self.cfg, line=line)
                self.track_key = key
                self.planner.memory = None
            tr = self.track
            local = np.asarray(ref['local'], float)
            ego = tr.project(local[:2], hint=ref.get('index'))
            o = None
            if opp is not None:
                centre = opp.footprint(OPP_LEN, OPP_WIDTH).mean(axis=0)
                i, s, dd = tr.project(transform(centre[None], local)[0], hint=ego[0])
                o = dict(i=i, s=s, d=dd, v=opp.speed)
            return self.planner.update(tr, ego, o, cap, allow, t, tr.s[int(ref['k'])])
        except (KeyError, TypeError, ValueError, IndexError):
            self.track, self.track_key = None, None
            return None


def drs_eligible(seen_ahead_t, now, window):
    """User 11-27: DRS for the main straight is earned on the approach (straight before the
    last corner), not at the line itself, where the corner exit hides the car ahead."""
    return seen_ahead_t is not None and 0. <= now - seen_ahead_t <= window


def is_corner(preview, threshold=.15):
    """Same bend test the planner uses for its 0.14 cap (route preview bearing)."""
    if preview is None:
        return False
    return abs(math.atan2(float(preview[1]), float(preview[0]))) > threshold


class DrsZone:
    """DRS zone (user 11-27), decided from our own sensors only:
    * opens BEFORE the last corner: drs_pre_m of learned path before the start line
      (node: remaining arc of the matched lap), and stays open through that corner,
    * at the line the zone continues over the main straight and ends once the NEXT
      corner has been turned (corner seen, then gone). The planner still caps bends at
      0.14, so DRS speed returns only on the straights. drs_zone_m is a safety end,
    * only the car BEHIND may use it: eligible when the opponent was seen ahead on the
      approach (drs_eligible), at the pre-start or at the line; once eligible we keep it
      to the end of the zone even after passing.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.active = False
        self.eligible = False
        self.start = None
        self.phase = None
        self.in_bend = False
        self.reason = 'NO_ZONE'

    def pre(self, pose, eligible):
        if self.active:
            return
        self.active, self.eligible, self.phase, self.in_bend = True, bool(eligible), 'PRE', False
        self.start = np.asarray(pose[:2], float).copy()
        self.reason = 'ZONE_PRE_BEHIND' if eligible else 'ZONE_PRE_NOT_BEHIND'

    def cross(self, pose, behind):
        keep = self.active and self.phase == 'PRE' and self.eligible
        self.active, self.eligible = True, bool(behind) or keep
        self.phase, self.in_bend = 'MAIN', False
        self.start = np.asarray(pose[:2], float).copy()
        self.reason = 'ZONE_BEHIND' if self.eligible else 'ZONE_NOT_BEHIND'

    def update(self, pose, corner):
        if not self.active:
            return
        d = float(np.linalg.norm(np.asarray(pose[:2], float) - self.start))
        if self.phase == 'PRE':
            if d > getattr(self.cfg, 'drs_pre_m', 1.0) + 1.0:   # line never crossed (missed gate)
                self.active, self.reason = False, 'ZONE_END_NO_LINE'
            return
        if d > self.cfg.drs_zone_m:
            self.active, self.reason = False, 'ZONE_END_DISTANCE'
        elif corner and d > .15:
            self.in_bend = True
        elif self.in_bend and not corner:
            self.active, self.reason = False, 'ZONE_END_AFTER_BEND'

    def usable(self):
        return self.active and self.eligible

    def reset(self):
        self.__init__(self.cfg)
