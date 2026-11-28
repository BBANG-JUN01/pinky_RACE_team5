"""Solo race (other team's robot, no communication): lidar opponent tracking,
follow / overtake (straight and measured corners), 5 cm gap, laps, DRS."""
import json
import math
import tempfile
import time
import unittest
from types import SimpleNamespace as NS

import numpy as np

import fake_ros
FAKE = fake_ros.install()

from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Scan, Observation, rollout
from pinky_loop_racer.geometry import transform
from pinky_loop_racer.opponent import segments, OpponentTracker, inflation, body_distance_each, Opponent
from pinky_loop_racer.solo import SoloDriver, OvertakeManager, DrsZone, is_corner, drs_eligible
from pinky_loop_racer.solo_rules import SoloRules, SoloConfig
from pinky_loop_racer.planning import Planner

N = 720


def box(cx, cy, length=.125, width=.12):
    """Opponent rectangle (heading +x) as 4 wall segments; (cx, cy) = body centre."""
    hx, hy = length / 2, width / 2
    c = [(cx + hx, cy + hy), (cx + hx, cy - hy), (cx - hx, cy - hy), (cx - hx, cy + hy)]
    return [(c[i], c[(i + 1) % 4]) for i in range(4)]


def corridor(half, x0=-.6, x1=2.):
    return [((x0, half), (x1, half)), ((x0, -half), (x1, -half)), ((x1, -half), (x1, half))]


def scan_of(segs, cfg, noise=0., rng=None):
    """Ray-cast the segments from the laser mount (base frame) into a LaserScan."""
    lx, ly, lyaw = cfg.laser_x, cfg.laser_y, cfg.laser_yaw
    inc = 2 * math.pi / N
    r = np.full(N, np.inf)
    for i in range(N):
        a = -math.pi + i * inc + lyaw
        dx, dy = math.cos(a), math.sin(a)
        best = np.inf
        for (x1, y1), (x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - lx) * ey - (y1 - ly) * ex) / den
            u = ((x1 - lx) * dy - (y1 - ly) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        r[i] = best
    if noise and rng is not None:
        r = r + rng.normal(0, noise, N)
    return Scan(r, -math.pi, inc, .02, 8., 0.)


def obs_of(segs, cfg=None, **kw):
    cfg = cfg or Config(solo=True)
    return Observation(scan_of(segs, cfg, **kw), cfg), cfg


class SegmentTest(unittest.TestCase):
    def test_finds_robot_ahead_not_walls(self):
        obs, _ = obs_of(corridor(.20) + box(.50, 0.))
        c = segments(obs)
        self.assertEqual(len(c), 1)
        self.assertAlmostEqual(c[0].center[0], .5 - .0625, delta=.03)
        self.assertAlmostEqual(c[0].center[1], 0., delta=.03)

    def test_empty_corridor_has_no_candidate(self):
        obs, _ = obs_of(corridor(.17))
        self.assertEqual(segments(obs), [])


class TrackerTest(unittest.TestCase):
    def run_track(self, speed, steps=12):
        cfg = Config(solo=True)
        tr = OpponentTracker()
        opp = None
        for k in range(steps):
            t = k * .1
            obs, _ = obs_of(corridor(.20) + box(.5 + speed * t, 0.), cfg)
            opp = tr.update(segments(obs), np.zeros(3), t)
        return opp

    def test_moving_box_is_opponent(self):
        opp = self.run_track(.10)
        self.assertIsNotNone(opp)
        self.assertAlmostEqual(opp.speed, .10, delta=.03)

    def test_static_box_is_only_an_obstacle(self):
        self.assertIsNone(self.run_track(0.))

    def test_vision_only_moving_box_needs_yolo_hint(self):
        cfg = Config(solo=True)
        tr = OpponentTracker(vision_only=True)
        opp = None
        for k in range(12):
            obs, _ = obs_of(corridor(.20) + box(.5 + .10 * k * .1, 0.), cfg)
            opp = tr.update(segments(obs), np.zeros(3), k * .1)
        self.assertIsNone(opp)          # moving wall-board end alone is never the opponent
        obs, _ = obs_of(corridor(.20) + box(.62, 0.), cfg)
        self.assertIsNotNone(tr.update(segments(obs), np.zeros(3), 1.2, hints=[(.56, 0.)]))

    def test_yolo_hint_confirms_at_once(self):
        cfg = Config(solo=True)
        tr = OpponentTracker()
        obs, _ = obs_of(corridor(.20) + box(.5, 0.), cfg)
        self.assertIsNotNone(tr.update(segments(obs), np.zeros(3), 0., hints=[(.44, 0.)]))


def opp_at(x, y, v=.08, cfg=None):
    """Opponent object as the tracker would give it (seen rear face)."""
    face = np.column_stack((np.full(7, x - .0625), np.linspace(y - .06, y + .06, 7)))
    return Opponent(center=face.mean(axis=0), vel=np.array([v, 0.]), points=face, seen=True, age=0., track=1)


def wall_hits(half, x0=-.3, x1=1.2):
    xs = np.arange(x0, x1, .01)
    return np.vstack((np.column_stack((xs, np.full(len(xs), half))), np.column_stack((xs, np.full(len(xs), -half)))))


class OvertakeTest(unittest.TestCase):
    def setUp(self):
        self.cfg = Config(solo=True)

    def test_follow_in_30cm_corridor(self):
        m = OvertakeManager(self.cfg)
        d = m.update(opp_at(.35, 0.), wall_hits(.15), .15, .15, True, False, 0.)
        self.assertEqual(d.state, 'FOLLOW')
        self.assertIn('NO_ROOM', d.reason)
        self.assertEqual(d.cap, .15)                      # still far: no need to slow yet
        d = m.update(opp_at(.20, 0.), wall_hits(.15), .15, .15, True, False, .1)
        self.assertLess(d.cap, .10)                       # close: about its speed (0.08)

    def test_follow_cap_stops_when_too_close(self):
        m = OvertakeManager(self.cfg)
        d = m.update(opp_at(.04 + .0625 + .02, 0., v=0.), wall_hits(.15), .1, .15, True, False, 0.)
        self.assertEqual(d.cap, 0.)

    def test_overtake_on_40cm_straight(self):
        m = OvertakeManager(self.cfg)
        # Opponent drives near the left wall: 21 cm free on its right >= 18 cm needed.
        d = m.update(opp_at(.35, .07), wall_hits(.20), .15, .15, True, False, 0.)
        self.assertEqual(d.state, 'OVERTAKE')
        self.assertTrue(d.reason.endswith('RIGHT'))
        self.assertLess(d.guide[1], 0.)
        # Our centre at least gap + half width away from its right side, inside the wall.
        self.assertLessEqual(d.guide[1], .01 - self.cfg.robot_gap - self.cfg.width / 2 + 1e-9)
        self.assertGreaterEqual(d.guide[1], -.20 + self.cfg.width / 2 + self.cfg.clearance)

    def test_not_faster_no_overtake(self):
        m = OvertakeManager(self.cfg)
        d = m.update(opp_at(.35, .07, v=.14), wall_hits(.20), .15, .15, True, False, 0.)
        self.assertEqual(d.state, 'FOLLOW')
        self.assertIn('NOT_FASTER', d.reason)

    def test_yellow_blocks_overtake(self):
        m = OvertakeManager(self.cfg)
        d = m.update(opp_at(.35, .07), wall_hits(.20), .15, .15, False, False, 0.)
        self.assertEqual(d.state, 'FOLLOW')
        self.assertIn('NOT_ALLOWED', d.reason)

    def test_corner_overtake_only_with_measured_room(self):
        m = OvertakeManager(self.cfg)
        # 30 cm corner, opponent in the middle: 9 cm each side -> follow.
        d = m.update(opp_at(.35, 0.), wall_hits(.15), .14, .14, True, True, 0.)
        self.assertEqual(d.state, 'FOLLOW')
        # 36 cm corner, opponent on the outside: 19+ cm inside -> slow corner overtake.
        m = OvertakeManager(self.cfg)
        d = m.update(opp_at(.35, .11), wall_hits(.18), .14, .14, True, True, 0.)
        self.assertEqual(d.state, 'OVERTAKE')
        self.assertTrue(d.reason.startswith('START_CORNER'))
        self.assertLessEqual(d.cap, self.cfg.corner_overtake_speed)
        # Corner overtaking switched off -> follow.
        m = OvertakeManager(Config(solo=True, corner_overtake=False))
        d = m.update(opp_at(.35, .11), wall_hits(.18), .14, .14, True, True, 0.)
        self.assertEqual(d.state, 'FOLLOW')
        self.assertIn('CORNER', d.reason)

    def test_abort_when_room_closes_then_retry_wait(self):
        m = OvertakeManager(self.cfg)
        m.update(opp_at(.35, .07), wall_hits(.20), .15, .15, True, False, 0.)
        # Still behind it and it moves over to our side: back to following, no retry for 1 s.
        d = m.update(opp_at(.25, -.01), wall_hits(.20), .15, .15, True, False, .1)
        self.assertEqual(d.state, 'FOLLOW')
        self.assertIn('RETRY_WAIT', d.reason)
        d = m.update(opp_at(.30, .07), wall_hits(.20), .1, .15, True, False, .5)
        self.assertIn('RETRY_WAIT', d.reason)
        d = m.update(opp_at(.30, .07), wall_hits(.20), .1, .15, True, False, 1.2)
        self.assertEqual(d.state, 'OVERTAKE')

    def test_abort_alongside_drops_back(self):
        m = OvertakeManager(self.cfg)
        m.update(opp_at(.35, .07), wall_hits(.20), .15, .15, True, False, 0.)
        # Side by side and the track narrows on our side (wall at -12 cm): drop back.
        walls = np.vstack((wall_hits(.20)[wall_hits(.20)[:, 1] > 0], wall_hits(.12)[wall_hits(.12)[:, 1] < 0]))
        d = m.update(opp_at(.0, .09), walls, .15, .15, True, False, .5)
        self.assertEqual(d.state, 'ABORT')
        self.assertLessEqual(d.cap, .08 - .03 + 1e-9)

    def test_passed_when_opponent_behind(self):
        m = OvertakeManager(self.cfg)
        m.update(opp_at(.35, .07), wall_hits(.20), .15, .15, True, False, 0.)
        d = m.update(opp_at(-.30, .07), wall_hits(.20), .15, .15, True, False, 3.)
        self.assertEqual(d.reason, 'PASSED')
        self.assertEqual(m.passes, 1)

    def test_drs_detection(self):
        m = OvertakeManager(self.cfg)
        self.assertTrue(m.update(opp_at(.20, 0.), wall_hits(.15), .15, .15, True, False, 0.).drs_ok)
        # 'Seen ahead' is enough (user 11-26): far ahead, off our line, still eligible.
        m = OvertakeManager(self.cfg)
        self.assertTrue(m.update(opp_at(1.2, .1), wall_hits(.20), .15, .15, True, False, 0.).drs_ok)
        m = OvertakeManager(self.cfg)
        self.assertFalse(m.update(opp_at(-.30, .1), wall_hits(.20), .15, .15, True, False, 0.).drs_ok)
        self.assertFalse(OvertakeManager(self.cfg).update(None, wall_hits(.20), .15, .15, True, False, 0.).drs_ok)

    def test_is_corner(self):
        self.assertFalse(is_corner(None))
        self.assertFalse(is_corner(np.array([.36, .02])))
        self.assertTrue(is_corner(np.array([.30, .12])))


class DrsZoneTest(unittest.TestCase):
    """User 11-27: DRS opens before the last corner (end of the approach straight), runs over
    the line and the main straight, and ends once the NEXT corner has been turned."""
    def test_line_through_next_corner(self):
        cfg = Config(solo=True, drs_zone_m=3.0)
        z = DrsZone(cfg)
        self.assertFalse(z.usable())
        z.cross(np.zeros(3), behind=True)
        z.update(np.array([.6, 0., 0.]), corner=False)
        self.assertTrue(z.usable())                        # passing it on the straight keeps DRS
        z.update(np.array([.9, 0., 0.]), corner=True)
        self.assertTrue(z.usable())                        # still in the next corner (planner caps 0.14 there)
        z.update(np.array([1.1, .2, 0.]), corner=False)
        self.assertFalse(z.usable())                       # corner done -> end
        self.assertEqual(z.reason, 'ZONE_END_AFTER_BEND')
        z.cross(np.zeros(3), behind=False)                 # we were ahead at the line
        z.update(np.array([.3, 0., 0.]), corner=False)
        self.assertFalse(z.usable())
        z.cross(np.zeros(3), behind=True)
        z.update(np.array([3.1, 0., 0.]), corner=False)
        self.assertEqual(z.reason, 'ZONE_END_DISTANCE')

    def test_opens_before_last_corner_and_keeps_through_it(self):
        cfg = Config(solo=True, drs_zone_m=3.0)
        z = DrsZone(cfg)
        z.pre(np.zeros(3), eligible=True)                  # end of the approach straight
        self.assertTrue(z.usable())
        z.update(np.array([.3, .1, 0.]), corner=True)      # the last corner: no end before the line
        z.update(np.array([.5, .4, 0.]), corner=False)
        self.assertTrue(z.usable())
        z.cross(np.array([.6, .6, 0.]), behind=False)      # car ahead hidden at the line: keeps the earned DRS
        self.assertTrue(z.usable())
        z.update(np.array([.6, 1.2, 0.]), corner=True)
        z.update(np.array([.8, 1.5, 0.]), corner=False)
        self.assertFalse(z.usable())

    def test_pre_not_eligible_can_still_earn_at_line(self):
        z = DrsZone(Config(solo=True))
        z.pre(np.zeros(3), eligible=False)
        self.assertFalse(z.usable())
        z.cross(np.array([.5, 0., 0.]), behind=True)
        self.assertTrue(z.usable())

    def test_pre_without_line_crossing_ends(self):
        cfg = Config(solo=True, drs_pre_m=1.0)
        z = DrsZone(cfg)
        z.pre(np.zeros(3), eligible=True)
        z.update(np.array([2.1, 0., 0.]), corner=False)    # missed the gate: pre zone limited
        self.assertFalse(z.usable())


class DrsEligibleTest(unittest.TestCase):
    def test_seen_on_the_approach_counts_at_the_line(self):
        """User 11-27: the car ahead is seen on the straight before the last corner; at the
        line (corner exit) it is hidden, but DRS is still earned for the main straight."""
        self.assertTrue(drs_eligible(100., 106., 10.))
        self.assertFalse(drs_eligible(100., 111., 10.))
        self.assertFalse(drs_eligible(None, 106., 10.))


class GapTest(unittest.TestCase):
    def test_inflation_adds_4cm_and_never_touches_us(self):
        cfg = Config(solo=True)
        opp = opp_at(.30, .0)
        pts = inflation(opp, cfg, cfg.robot_gap - cfg.clearance)
        self.assertGreater(len(pts), 20)
        fp = opp.footprint()
        c = fp.mean(axis=0)
        ox = np.maximum(np.abs(pts[:, 0] - c[0]) - .0625, 0)
        oy = np.maximum(np.abs(pts[:, 1] - c[1]) - .06, 0)
        d = np.hypot(ox, oy)
        self.assertGreater(np.sum(np.abs(d - .04) < .003), 20)   # body perimeter: 4 cm out
        close = opp_at(.04 + .0625 + .02, 0.)
        pts = inflation(close, cfg, .04)
        self.assertTrue(np.all(body_distance_each(pts, cfg) > cfg.clearance + .012 - 1e-9))

    def test_planner_keeps_5cm_from_opponent_beside_us(self):
        """40 cm straight, opponent just ahead-left: the chosen arc keeps >= ~5 cm."""
        cfg = Config(solo=True)
        segs = corridor(.20) + box(.22, .08)
        obs, _ = obs_of(segs, cfg)
        drv = SoloDriver(cfg)
        # Confirm it as the opponent through a YOLO hint, then inflate.
        d = drv.step(obs, np.zeros(3), 0., .12, .15, True, False, hints=[(.16, .08)])
        self.assertGreater(len(d.extra_hits), 0)
        real = drv.tracker.opponent(np.zeros(3), 0.).footprint()
        obs.hits = np.vstack((obs.hits, d.extra_hits))
        plan = Planner(cfg).plan(obs, (.12, 0.), d.cap if d.state != 'NONE' else .15, d.guide, d.weight)
        self.assertIn(plan.reason, ('DRIVE', 'TURN'))
        path = rollout(plan.v, plan.w, cfg, cfg.reaction_time, horizon=max(.55, min(1., .16 / max(plan.v, .04))))
        edges = np.vstack([a + (b - a) * np.linspace(0, 1, 15)[:, None] for a, b in zip(real, np.roll(real, -1, 0))])
        from pinky_loop_racer.geometry import min_body_distance
        self.assertGreater(min_body_distance(edges, path, cfg), .045)


class StoppedOpponentTest(unittest.TestCase):
    def test_stopped_pinky_is_an_obstacle_to_pass_not_to_follow(self):
        """Field 11-27: a parked Pinky ahead was followed, the overtake aborted with no room,
        and we ended pinned beside it. A stopped car gets no follow cap and no overtake
        state; the 5 cm ring stays so the planner drives around it."""
        cfg = Config(solo=True)
        obs, _ = obs_of(corridor(.20) + box(.45, -.08), cfg)
        drv = SoloDriver(cfg)
        for k in range(8):
            d = drv.step(obs, np.zeros(3), k * .1, .12, .15, True, False, hints=[(.39, -.08)])
        self.assertEqual(d.reason, 'OPPONENT_STOPPED')
        self.assertEqual(d.state, 'NONE')
        self.assertGreaterEqual(d.cap, .15)
        self.assertGreater(len(d.extra_hits), 0)
        obs.hits = np.vstack((obs.hits, d.extra_hits))
        plan = Planner(cfg).plan(obs, (.12, 0.), .15, d.guide, d.weight)
        self.assertIn(plan.reason, ('DRIVE', 'TURN'))
        self.assertGreater(plan.v, 0.)


    def test_parked_pinky_blocking_a_30cm_corner_means_wait(self):
        cfg = Config(solo=True)
        obs, _ = obs_of(corridor(.15) + box(.25, 0.), cfg)
        drv = SoloDriver(cfg)
        for k in range(8):
            d = drv.step(obs, np.zeros(3), k * .1, .05, .15, True, True, hints=[(.19, 0.)])
        self.assertEqual((d.reason, d.cap), ('OPPONENT_STOPPED_WAIT', 0.))


class SoloDriverTimingTest(unittest.TestCase):
    def test_step_is_cheap(self):
        """Pi budget: planner cycle limit 160 ms. The solo step must stay a few ms."""
        cfg = Config(solo=True)
        drv = SoloDriver(cfg)
        rng = np.random.default_rng(1)
        obss = [obs_of(corridor(.20) + box(.5 + .01 * k, .05), cfg, noise=.003, rng=rng)[0] for k in range(10)]
        t0 = time.perf_counter()
        for k, o in enumerate(obss):
            drv.step(o, np.zeros(3), k * .1, .12, .15, True, False)
        ms = (time.perf_counter() - t0) * 1000 / len(obss)
        print(f'\n  solo step: {ms:.2f} ms/cycle (PC)')
        self.assertLess(ms, 15.)


def go(rules, t=0.):
    rules.feed('start_light', {'state': 'IDLE'}, t)
    rules.feed('start_light', {'state': 'GO'}, t)


class SoloRulesTest(unittest.TestCase):
    def test_waits_for_go_and_normal_is_015(self):
        r = SoloRules()
        self.assertEqual(r.evaluate(0.)['reason'], 'WAIT_START_LIGHT')
        r.feed('start_light', {'state': 'GO'}, 0.)          # left-over GO: not a start
        self.assertEqual(r.evaluate(0.)['cap'], 0.)
        go(r)
        out = r.evaluate(0.)
        self.assertEqual((out['cap'], out['reason'], out['drs'], out['overtake']), (.15, 'NORMAL', False, True))

    def test_laps_and_finish(self):
        r = SoloRules(SoloConfig(race_laps=2))
        go(r)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 1.)        # before GO? no: after GO, crossing 1 = start line
        self.assertEqual(r.laps, 0)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 3.)        # too soon: same crossing
        self.assertEqual(r.laps, 0)
        r.feed('lap', {'event': 'LAP_START'}, 20.)          # after an invalidated lap: still a crossing
        self.assertEqual(r.laps, 1)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 40.)
        out = r.evaluate(40.)
        # After the line: slow to the end of the straight (planner stops there), then hold.
        self.assertEqual((out['laps'], out['finished'], out['cap'], out['reason'], out['finishing']),
                         (2, True, .06, 'FINISH_COAST', True))
        self.assertEqual(r.evaluate(66.)['cap'], 0.)           # safety hold 25 s after the line
        self.assertEqual(out['lap_times'], [19., 20.])

    def test_start_on_the_line_lap1_timed_from_go(self):
        """Grid ON the marker line (rule): lap 1 runs from GO to the next crossing."""
        r = SoloRules(SoloConfig(race_laps=2, start_behind_gate=False))
        go(r, 0.)
        r.feed('lap', {'event': 'LAP_START'}, 2.)            # nose on the line: crossing right after GO
        self.assertEqual((r.laps, r.crossings), (0, 0))      # is the start itself, not lap 1
        r.feed('lap', {'event': 'LAP_START'}, 22.)
        self.assertEqual(r.laps, 1)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 43.)
        out = r.evaluate(43.)
        self.assertEqual((out['laps'], out['finished']), (2, True))
        self.assertEqual(out['lap_times'], [22., 21.])

    def test_start_on_line_without_start_light(self):
        """--no-start-light test runs: the first crossing (nose on the line) starts lap 1."""
        r = SoloRules(SoloConfig(race_laps=2, start_behind_gate=False, start_required=False))
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        self.assertEqual(r.laps, 0)
        for t in (60., 121.):
            r.feed('lap', {'event': 'LAP_COMPLETE'}, t)
        self.assertEqual((r.laps, r.finished, r.lap_times), (2, True, [59., 61.]))

    def test_drs_alone_without_start_light_from_lap_1(self):
        """--drs-alone test runs: no start light, DRS allowed from the first lap."""
        r = SoloRules(SoloConfig(start_required=False, drs_enabled=True, drs_from_lap=1))
        out = r.evaluate(0.)
        self.assertEqual((out['drs'], out['reason']), (True, 'DRS_ENABLED'))

    def test_no_lap_limit_by_default(self):
        r = SoloRules()
        go(r)
        for k in range(12):
            r.feed('lap', {'event': 'LAP_COMPLETE'}, 1. + 20 * k)
        self.assertEqual(r.laps, 11)
        self.assertFalse(r.finished)                       # only the checkered flag ends it

    def test_lap_events_before_go_ignored(self):
        r = SoloRules()
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 0.)
        go(r, 1.)
        self.assertEqual(r.crossings, 0)

    def test_checkered_normal_speed_then_stop_at_next_line(self):
        r = SoloRules(SoloConfig(race_laps=9))
        go(r)
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 60.)
        r.feed('flag', {'race_flag': 'CHECKERED'}, 100.)
        out = r.evaluate(100.)
        self.assertFalse(r.finished)                        # no slowing down at the flag
        self.assertEqual((out['cap'], out['reason']), (.15, 'NORMAL'))
        self.assertIn('CHECKERED', out['reasons'])
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 119.)    # first line after the flag: stop sequence
        self.assertTrue(r.finished)
        out = r.evaluate(119.)
        self.assertEqual((out['finished'], out['reason'], out['finishing'], out['overtake']),
                         (True, 'FINISH_COAST', True, False))
        out = r.evaluate(119. + SoloConfig().finish_coast_max_s + 1)
        self.assertEqual((out['cap'], out['reason']), (0., 'FINISHED'))

    def test_checkered_just_before_line_ends_at_that_crossing(self):
        r = SoloRules(SoloConfig(race_laps=9))
        go(r)
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 60.)
        r.feed('flag', {'race_flag': 'CHECKERED'}, 118.5)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 119.)
        self.assertTrue(r.finished)

    def test_checkered_without_start_light(self):
        r = SoloRules(SoloConfig(start_required=False, start_behind_gate=False))
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 60.)
        r.feed('flag', {'race_flag': 'CHECKERED', 'flag': 'checker'}, 100.)
        self.assertIn('CHECKERED', r.evaluate(100.)['reasons'])
        self.assertFalse(r.finished)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 119.)
        self.assertTrue(r.finished)

    def test_latched_checkered_without_sighting_ignored_without_start_light(self):
        r = SoloRules(SoloConfig(start_required=False, start_behind_gate=False))
        r.feed('flag', {'race_flag': 'CHECKERED', 'flag': None}, 2.)   # left over in the detector
        self.assertNotIn('CHECKERED', r.evaluate(2.)['reasons'])
        self.assertFalse(r.finished)

    def test_checkered_seen_after_the_line(self):
        r = SoloRules(SoloConfig(race_laps=9))
        go(r)
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 60.)
        r.feed('flag', {'race_flag': 'CHECKERED'}, 62.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 120.)
        self.assertTrue(r.finished)

    def test_yellow_half_speed_no_overtake_no_drs_green_back(self):
        r = SoloRules(SoloConfig(drs_enabled=True, drs_from_lap=1))
        go(r)
        r.feed('flag', {'race_flag': 'YELLOW'}, 0.)
        out = r.evaluate(0.)
        self.assertEqual((out['cap'], out['reason'], out['overtake'], out['drs']), (.075, 'YELLOW', False, False))
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': 'GREEN'}, .6)   # yellow out of view >= 0.5 s
        out = r.evaluate(.6)
        self.assertEqual((out['overtake'], out['drs']), (True, True))

    def test_red_latched_and_no_person_input(self):
        r = SoloRules()
        go(r)
        r.feed('flag', {'race_flag': 'RED'}, 0.)
        r.feed('flag', {'race_flag': 'NORMAL'}, .1)
        self.assertEqual(r.evaluate(.1)['reason'], 'RED_FLAG')
        r = SoloRules()
        go(r)
        r.feed('person_stop', {'state': 'STOP'}, 5.)       # removed: a stray publisher never stops us
        self.assertNotIn('PERSON', r.evaluate(5.)['reason'])

    def test_drs_off_by_default_and_from_lap_2(self):
        r = SoloRules()
        go(r)
        self.assertFalse(r.evaluate(0.)['drs'])
        r = SoloRules(SoloConfig(drs_enabled=True))
        go(r)
        self.assertFalse(r.evaluate(0.)['drs'])             # lap 1
        r.feed('lap', {'event': 'LAP_START'}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE'}, 20.)
        out = r.evaluate(20.)
        self.assertEqual((out['drs'], out['cap']), (True, .25))
        r.feed('flag', {'race_flag': 'YELLOW'}, 20.)
        self.assertFalse(r.evaluate(20.)['drs'])

    def test_yellow_only_cleared_by_green_and_kept_when_flag_lost(self):
        r = SoloRules()
        go(r)
        r.feed('flag', {'race_flag': 'YELLOW', 'flag': 'yellow'}, 0.)
        out = r.evaluate(5.)                                  # flag detector silent for 5 s
        self.assertEqual(out['reason'], 'YELLOW')
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': None}, 5.)   # no green seen: stays yellow
        self.assertEqual(r.evaluate(5.)['reason'], 'YELLOW')
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': 'green', 'reason': 'green_clears_yellow'}, 5.)
        self.assertEqual(r.evaluate(5.)['reason'], 'NORMAL')

    def test_red_wins_and_only_new_race_clears_it(self):
        r = SoloRules()
        go(r)
        r.feed('flag', {'race_flag': 'RED', 'flag': 'red'}, 0.)
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': 'green'}, .1)
        r.feed('flag', {'race_flag': 'YELLOW', 'flag': 'yellow'}, .2)
        self.assertEqual((r.evaluate(.2)['cap'], r.evaluate(.2)['reason']), (0., 'RED_FLAG'))
        r.reset()                                             # race/solo_reset: from the start
        go(r, 1.)
        self.assertEqual(r.evaluate(1.)['reason'], 'NORMAL')

    def test_config_validation(self):
        with self.assertRaises(ValueError):
            SoloConfig(race_laps=-1).validate()
        with self.assertRaises(ValueError):
            Config(solo=True, overtake_guide_weight=0.).validate()


@unittest.skipUnless(FAKE, 'real rclpy present: node tests use the fake ROS layer')
class SoloNodeTest(unittest.TestCase):
    def setUp(self):
        fake_ros.Node.overrides = {}

    def tearDown(self):
        fake_ros.Node.overrides = {}

    def test_race_solo_node(self):
        from pinky_loop_racer import race_solo as S
        n = S.RaceSolo()
        for t in ('vision/start_light', 'vision/flag', 'loop/lap', 'race/solo_reset'):
            self.assertIn(t, n.subscriptions)
        self.assertNotIn('vision/person_stop', n.subscriptions)
        n.tick()
        out = json.loads(n.publishers['race/limit'].sent[-1].data)
        self.assertEqual((out['cap'], out['mode']), (0., 'solo'))
        String = fake_ros.sys.modules['std_msgs.msg'].String
        n.receive('start_light', String(data='{"state":"IDLE"}'))
        n.receive('start_light', String(data='{"state":"GO"}'))
        n.receive('flag', String(data='not json'))           # must not raise
        n.tick()
        out = json.loads(n.publishers['race/limit'].sent[-1].data)
        self.assertEqual((out['cap'], out['reason']), (.15, 'NORMAL'))

    def test_racer_solo_constructs_and_drives_with_opponent(self):
        from pinky_loop_racer import node as N
        from unittest import mock
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'solo': True, 'race_limit_required': True}
            r = N.Racer()
            self.assertIn('vision/opponent', r.subscriptions)
            String = fake_ros.sys.modules['std_msgs.msg'].String
            r.opponent_cb(String(data=json.dumps({'opponents': [{'range_valid': True, 'confidence': .9,
                                                                  'forward': .29, 'lateral': .07}]})))
            self.assertEqual(r.opp_hints, [(.29, .07)])
            cfg = r.cfg
            scan = scan_of(corridor(.20) + box(.35, .07), cfg)
            stubs = dict(fresh=lambda *a: True, velocity=lambda m: (.12, 0.), scan_data=lambda m: scan,
                         ros_now=lambda n: 0., odom_pose=lambda m: np.zeros(3))
            patch = mock.patch.multiple(N, **stubs)
            patch.start()
            self.addCleanup(patch.stop)
            r.local.update = lambda *a: np.zeros(3)
            r.local.reset_detected = False
            r.odom = NS(header=NS(stamp=NS(sec=0, nanosec=0)))
            r.scan = object()
            r.race_limit = {'cap': .15, 'reason': 'NORMAL', 'overtake': True, 'drs': False}
            r.race_limit_rx = time.monotonic()
            r.control()
            st = json.loads(r.publishers['loop/status'].sent[-1].data)
            self.assertIn(st['solo']['state'], ('FOLLOW', 'OVERTAKE'))
            self.assertLessEqual(st['speed_cap'], .15)
            self.assertFalse(st['drs'])
            self.assertEqual(st['solo']['mode'], 'local')         # no lap reference yet
            # With a matched lap reference the node hands it to SoloDriver (racing line mode).
            from test_racing_line import stadium
            e = r.experience
            rec = stadium()
            e.data = dict(records=rec, caps=[.15] * len(rec))
            e.last_k, e.last_local, e.index = 7, np.array([.0, 0., 0.]), 0
            e.target = lambda *a: (np.array([.22, 0.]), .15, True)
            r.control()
            st = json.loads(r.publishers['loop/status'].sent[-1].data)
            self.assertEqual(st['solo']['mode'], 'racing_line', st['solo'])
            self.assertLessEqual(st['speed_cap'], .15)
            e.data = None
            r.experience.close()
            r.lap_writer.close()


    def test_racer_coop_race_tracks_opponent_and_uses_manager_drs(self):
        """Two-robot race (--race, not --solo): same lidar follow/overtake/5 cm gap;
        DRS comes from race/limit (race_manager), not from the solo DRS zone."""
        from pinky_loop_racer import node as N
        from unittest import mock
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'race_limit_required': True}
            r = N.Racer()
            self.assertTrue(r.coop)
            self.assertIsNotNone(r.solo)
            cfg = r.cfg
            scan = scan_of(corridor(.20) + box(.35, .07), cfg)
            stubs = dict(fresh=lambda *a: True, velocity=lambda m: (.12, 0.), scan_data=lambda m: scan,
                         ros_now=lambda n: 0., odom_pose=lambda m: np.zeros(3))
            patch = mock.patch.multiple(N, **stubs)
            patch.start()
            self.addCleanup(patch.stop)
            r.local.update = lambda *a: np.zeros(3)
            r.local.reset_detected = False
            r.odom = NS(header=NS(stamp=NS(sec=0, nanosec=0)))
            r.scan = object()
            for k in range(8):                       # opponent moving away -> confirmed track
                scan = scan_of(corridor(.20) + box(.35 + .01 * k, .07), cfg)
                N.scan_data = lambda m, s=scan: s
                r.race_limit = {'cap': .25, 'reason': 'DRS', 'overtake': False, 'overtake_allowed': False, 'drs': True}
                r.race_limit_rx = time.monotonic()
                r.scan = object(); r.last_stamp = None
                r.control()
            st = json.loads(r.publishers['loop/status'].sent[-1].data)
            self.assertTrue(st['drs'])                # manager DRS passes through
            self.assertIsNone(st['drs_zone'])
            self.assertNotEqual(st['solo']['state'], 'OVERTAKE')   # rules forbid passing (e.g. yellow)
            r.experience.close()
            r.lap_writer.close()

    def test_practice_laps_then_grid_stop_before_line(self):
        """--practice-laps N: after N timed laps, slow down and hold grid_stop_m before the marker line."""
        from pinky_loop_racer import node as N
        from unittest import mock
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'lap_source': 'marker', 'practice_laps': 2, 'grid_stop_m': .4}
            r = N.Racer()
            r.gate.pose = lambda: np.array([2., 0., 0.])          # line at x=2, driving +x
            r.gate.mode = 'pair'
            r.gate.offsets = {0: np.array([0., .17]), 1: np.array([0., -.17])}
            r.odom = object()
            status = {'travelled_m': 5.}
            r.memory.status = lambda: status
            pose = [np.zeros(3)]
            with mock.patch.object(N, 'odom_pose', lambda m: pose[0]):
                r.memory.laps = 1
                pose[0] = np.array([1.5, 0., 0.])
                self.assertIsNone(r.grid_cap(None))                 # still practising
                r.memory.laps = 2
                pose[0] = np.array([.5, 0., 0.])
                self.assertIsNone(r.grid_cap(None))                 # far from the line
                pose[0] = np.array([1.3, 0., 0.])
                c = r.grid_cap(None)
                self.assertTrue(.03 <= c < .15)                     # approaching: slow down
                pose[0] = np.array([1.3, 1.0, 3.1])
                self.assertIsNone(r.grid_cap(None))                 # other side of the loop
                status['travelled_m'] = .5
                pose[0] = np.array([1.59, 0., 0.])
                self.assertIsNone(r.grid_cap(None))                 # just completed the lap
                status['travelled_m'] = 5.
                self.assertEqual(r.grid_cap(None), 0.)              # 0.4 m before the line: hold
                pose[0] = np.array([.5, 0., 0.])
                self.assertEqual(r.grid_cap(None), 0.)              # latched
                r.armed_cb(NS(data=False)); r.armed_cb(NS(data=True))
                self.assertIsNone(r.grid_cap(None))                 # re-armed: drive again
            r.experience.close()
            r.lap_writer.close()

    def test_drs_ends_at_the_first_bend_of_the_learned_path(self):
        """DRS zone = start line .. next corner (user 11-26), not a fixed distance."""
        from pinky_loop_racer import node as N
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'race_limit_required': True}
            r = N.Racer()
            # 2 m straight (2 cm steps), then a 90 deg bend over 0.3 m.
            rows = [{'pose': [.02 * i, 0., 0.]} for i in range(100)]
            rows += [{'pose': [2. + .02 * i, 0., -math.pi / 2 * i / 15]} for i in range(1, 16)]
            r.experience.data = {'records': rows}
            r.experience.index = 10                       # 0.2 m after the line
            self.assertFalse(r.bend_ahead(True))
            r.experience.index = 70                       # 1.4 m: bend 0.6 m ahead, beyond the 0.3 m lookahead
            self.assertFalse(r.bend_ahead(True))
            r.experience.index = 90                       # 1.8 m: bend 0.2 m ahead
            self.assertTrue(r.bend_ahead(True))
            self.assertFalse(r.bend_ahead(False))         # no learned match: not from the path
            r.corner = True                               # lidar preview bends (e.g. around the
            r.experience.index = 10                       # opponent we pass): ignored with a match
            self.assertFalse(r.bend(True))
            self.assertTrue(r.bend(False))
            r.experience.close()
            r.lap_writer.close()

if __name__ == '__main__':
    unittest.main()
