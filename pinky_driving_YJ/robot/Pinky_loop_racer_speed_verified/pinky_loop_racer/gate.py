"""Start/finish gate from floor markers, kept in the wheel-odometry frame.

Each approach to the gate is a fresh "visit": sightings are converted to odom
coordinates with the robot pose at the image time and median-filtered, so slow
odometry drift is re-measured every lap.

Gate definition (before the first lap starts):
  * both markers seen  -> centre = midpoint, yaw = normal of the pair (pair mode)
  * only one marker    -> centre = that marker, yaw = robot heading while it
                          looks at it (robot placed facing the gate; single mode)
Every marker's position in the gate frame is remembered (a marker first seen
later is learned), so afterwards ANY visible marker moves the gate rigidly.
After lock() (first lap started) the frame is never redefined, because learned
laps are stored in it. Heading drift is removed by relocalize() (lidar ICP).
"""
import math
import numpy as np
from .geometry import transform, wrap, relative, compose
from .odometry import icp
from scipy.spatial import cKDTree


def _slide(source, target, estimate, reach, step=.025, yaw_reach=math.radians(18), yaw_step=math.radians(3)):
    """Coarse search along the grid heading (the straight) and in heading: the end-of-straight
    wall is few points, so trimmed ICP alone would drop it and slide along the side walls, and
    odometry heading drifts ~10 deg a lap. Subsampled so it stays ~20 ms on the Pi."""
    tree = cKDTree(target); src = np.asarray(source, float)
    if len(src) > 50: src = src[np.linspace(0, len(src) - 1, 50).astype(int)]
    best = (-1., np.asarray(estimate, float))
    for dyaw in np.arange(-yaw_reach, yaw_reach + 1e-9, yaw_step):
        for d in np.arange(-reach, reach + 1e-9, step):
            est = np.asarray(estimate, float) + np.array([d, 0., dyaw])
            dist, _ = tree.query(transform(src, est))
            score = float(np.mean(dist < .04))
            if score > best[0]: best = (score, est)
    return best[1]


def _rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw); return np.array([[c, -s], [s, c]])


class MarkerGate:
    VISIT_GAP = 3.0       # s without sightings -> next sighting starts a new visit
    MIN_SIGHTINGS = 2
    SINGLE_SIGHTINGS = 6  # sightings of one marker before a single-marker gate is made
    SINGLE_HALF = .70     # crossing half-width when the gate centre is a track-edge marker
    START_HALF = .45      # crossing half-width of a gate taken from the grid pose (start ON the line)
    START_MAX_SHIFT = .35 # largest ICP position correction accepted for a start gate [m]

    def __init__(self, cfg):
        self.cfg = cfg; self.ids = (int(cfg.marker_id_a), int(cfg.marker_id_b))
        self.visit = {i: [] for i in self.ids}; self.headings = []; self.last_seen = None
        self.centre = None; self.yaw = None; self.offsets = {}; self.mode = None
        self.width0 = None; self.locked = False
        self.rejected = 0; self.updates = 0; self.reason = 'NO_MARKER_SEEN'
        self.ref_scan = None; self.relocalized = 0; self.last_icp = None

    def lock(self): self.locked = True

    def set_start(self, robot_pose, front, hits):
        """Start ON the line (rule): the robot is placed with its nose on the marker line, so the
        line is known exactly from the grid pose, without seeing the markers. The walls seen
        here are the reference for lidar re-localisation of the line at every later crossing
        (position and heading: the markers are hard to read while turning into the straight)."""
        p = np.asarray(robot_pose, float)
        if p.shape != (3,) or not np.all(np.isfinite(p)) or len(hits) < 60: return False
        self.centre = transform(np.array([[float(front), 0.]]), p)[0]; self.yaw = float(p[2])
        self.offsets = {}; self.mode = 'start'; self.locked = True; self.reason = 'GATE_FROM_GRID'
        self.ref_scan = (np.asarray(hits, float)[::2].copy(), relative(self.pose(), p)); self.updates += 1
        return True

    def observe(self, marker_id, base_xy, robot_pose, now):
        """base_xy: marker on the floor in the base frame at the image time; robot_pose: odom at that time."""
        if marker_id not in self.visit: return False
        base_xy = np.asarray(base_xy, float)
        if not np.all(np.isfinite(base_xy)) or not .05 < np.linalg.norm(base_xy) < self.cfg.marker_max_range: return False
        if self.last_seen is not None and now - self.last_seen > self.VISIT_GAP:
            self.visit = {i: [] for i in self.ids}; self.headings = []      # new approach: re-measure
        self.last_seen = now
        self.visit[marker_id].append(transform(base_xy[None, :], robot_pose)[0])
        self.visit[marker_id] = self.visit[marker_id][-15:]
        self.headings.append(float(robot_pose[2])); self.headings = self.headings[-30:]
        self._update(np.asarray(robot_pose, float))
        return True

    def _pair(self, fa, fb, robot_pose):
        """(centre, yaw, width) from both markers, or None if implausible."""
        span = fb - fa; width = float(np.linalg.norm(span))
        if not .10 < width < 2.5: self.rejected += 1; self.reason = 'MARKER_PAIR_IMPLAUSIBLE'; return None
        if self.width0 is not None and abs(width - self.width0) > max(.10, .3 * self.width0):
            self.rejected += 1; self.reason = 'MARKER_PAIR_WIDTH_CHANGED'; return None
        normal = np.array([-span[1], span[0]]) / width; yaw = math.atan2(normal[1], normal[0])
        ref = self.yaw if self.yaw is not None else robot_pose[2]
        if abs(wrap(yaw - ref)) > math.pi / 2: yaw = wrap(yaw + math.pi)
        return (fa + fb) / 2, yaw, width

    def _update(self, robot_pose):
        if self.mode == 'start': return          # line fixed by the grid pose; lidar re-localises it
        fresh = {i: np.median(np.array(v), axis=0) for i, v in self.visit.items() if len(v) >= self.MIN_SIGHTINGS}
        a, b = self.ids
        if a in fresh and b in fresh and (not self.locked or self.mode == 'pair'):
            p = self._pair(fresh[a], fresh[b], robot_pose)
            if p is None: return
            centre, yaw, width = p
            if self.width0 is None: self.width0 = width
            self.centre, self.yaw = centre, yaw          # locked pair: re-measured, offsets kept
            if not self.locked:
                R = _rot(-yaw); self.offsets = {a: R @ (fresh[a] - centre), b: R @ (fresh[b] - centre)}; self.mode = 'pair'
        elif self.centre is None:
            if len(fresh) == 1:
                i = next(iter(fresh))
                if len(self.visit[i]) >= self.SINGLE_SIGHTINGS:
                    h = np.array(self.headings)
                    self.yaw = math.atan2(np.mean(np.sin(h)), np.mean(np.cos(h)))
                    self.centre = fresh[i].copy(); self.offsets = {i: np.zeros(2)}; self.mode = 'single'
                else: self.reason = 'WAITING_MORE_SIGHTINGS'; return
            else: self.reason = 'WAITING_MARKERS'; return
        else:
            known = [i for i in fresh if i in self.offsets]
            if not known: self.reason = 'ONLY_UNLEARNED_MARKER_VISIBLE'; return
            R = _rot(self.yaw)
            self.centre = np.mean([fresh[i] - R @ self.offsets[i] for i in known], axis=0)
        # Learn the gate-frame position of a marker seen together with a known one.
        if any(i in self.offsets for i in fresh):
            R = _rot(-self.yaw)
            for i in fresh:
                if i not in self.offsets: self.offsets[i] = R @ (fresh[i] - self.centre)
        self.updates += 1; self.reason = 'GATE_OK'

    # ---- heading drift: lidar re-localisation at every crossing ----------------
    def remember_scan(self, hits, robot_pose):
        """Store the walls seen at the first gate crossing (robot frame) and where the gate was."""
        g = self.pose()
        if g is None or self.ref_scan is not None or len(hits) < 60: return False
        self.ref_scan = (np.asarray(hits, float)[::2].copy(), relative(g, robot_pose)); return True

    def relocalize(self, hits, robot_pose):
        """At a later crossing: ICP of the current walls against the stored ones gives the robot's
        heading relative to the first crossing, i.e. the gate yaw free of accumulated odometry
        heading drift. Position still comes from the markers (ICP slides along straight walls).
        Returns the corrected gate pose (and adopts it), or None if the match is not trustworthy."""
        g = self.pose()
        if g is None or self.ref_scan is None or len(hits) < 60: return None
        ref_hits, gate_in_ref = self.ref_scan
        guess = compose(gate_in_ref, relative(robot_pose, g))
        src = np.asarray(hits, float)[::2]
        if self.mode == 'start':
            # Coarse pass with a wide gate first: the odometry error along the straight can be
            # larger than the fine gate, and only the end-of-straight wall pins that direction.
            guess = _slide(src, ref_hits, guess, self.START_MAX_SHIFT)
        pose, fraction, loss = icp(src, ref_hits, guess)
        gate_now = relative(gate_in_ref, pose)
        yaw = wrap(robot_pose[2] + gate_now[2]); dyaw = wrap(yaw - g[2])
        self.last_icp = dict(fraction=round(fraction, 3), loss=round(loss, 4), yaw_correction_deg=round(math.degrees(dyaw), 2))
        if fraction < .6 or loss > .025 or abs(dyaw) > math.radians(25): self.last_icp['used'] = False; return None
        if self.mode == 'start':
            # No markers to place the line: take the position from the scan match too. The line
            # sits just before the end-of-straight walls, so the match is constrained along it.
            centre = transform(gate_now[None, :2], robot_pose)[0]; shift = float(np.linalg.norm(centre - self.centre))
            self.last_icp['shift_m'] = round(shift, 3)
            if shift > self.START_MAX_SHIFT: self.last_icp['used'] = False; return None
            self.centre = centre
        self.yaw = yaw; self.relocalized += 1; self.last_icp['used'] = True   # offsets are in the gate frame
        return self.pose()

    @property
    def half_width(self):
        if self.mode == 'pair':
            a, b = self.ids; return float(np.linalg.norm(self.offsets[b] - self.offsets[a])) / 2
        if self.mode == 'start': return self.START_HALF
        return self.SINGLE_HALF if self.mode == 'single' else None

    def pose(self):
        return None if self.centre is None else np.array([self.centre[0], self.centre[1], self.yaw])

    def status(self):
        p = self.pose(); hw = self.half_width
        return dict(reason=self.reason, mode=self.mode, locked=self.locked,
                    gate=None if p is None else [round(float(v), 3) for v in p],
                    width_m=None if hw is None or self.mode != 'pair' else round(2 * hw, 3),
                    known_markers=sorted(self.offsets), updates=self.updates, rejected=self.rejected,
                    relocalized=self.relocalized, last_icp=self.last_icp,
                    visit_sightings={i: len(v) for i, v in self.visit.items()})
