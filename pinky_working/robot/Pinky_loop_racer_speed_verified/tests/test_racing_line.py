"""Racing line from our own lap records (no map) + overtaking line planner."""
import math
import unittest

import numpy as np

import fake_ros
fake_ros.install()

from pinky_loop_racer.config import Config
from pinky_loop_racer.racing_line import TrackModel, OvertakePlanner, OpponentLine, racing_line
from pinky_loop_racer import line as line_opt

STRAIGHT, RADIUS = 1.2, .45


def stadium(ds=.03, straight_w=.40, corner_w=.30):
    """Closed lap: two straights (40 cm wide) and two half circles (30 cm wide),
    driven on the centre line like a first cautious lap. Records like the racer's."""
    pts = []
    total = 2 * STRAIGHT + 2 * math.pi * RADIUS
    for s in np.arange(0, total, ds):
        if s < STRAIGHT:
            x, y, h, w = s, 0., 0., straight_w
        elif s < STRAIGHT + math.pi * RADIUS:
            a = (s - STRAIGHT) / RADIUS
            x, y, h, w = STRAIGHT + RADIUS * math.sin(a), RADIUS - RADIUS * math.cos(a), a, corner_w
        elif s < 2 * STRAIGHT + math.pi * RADIUS:
            q = s - STRAIGHT - math.pi * RADIUS
            x, y, h, w = STRAIGHT - q, 2 * RADIUS, math.pi, straight_w
        else:
            a = (s - 2 * STRAIGHT - math.pi * RADIUS) / RADIUS
            x, y, h, w = -RADIUS * math.sin(a), RADIUS + RADIUS * math.cos(a), math.pi + a, corner_w
        pts.append(dict(pose=[x, y, math.atan2(math.sin(h), math.cos(h))], left=w / 2, right=w / 2))
    return pts


class RacingLineTest(unittest.TestCase):
    def test_min_curvature_inside_corridor(self):
        cfg = Config(solo=True, racing_line=True)
        rec = stadium()
        poses, info = racing_line(rec, cfg)
        self.assertTrue(info['changed'])
        self.assertLess(info['curvature_after'], .8 * info['curvature_before'])
        tm = TrackModel(rec, cfg, line=poses)
        for i in range(tm.n):
            lo, hi = tm.bounds(i, cfg.racing_line_margin)
            self.assertGreaterEqual(tm.line_d[i], lo - 2e-3)
            self.assertLessEqual(tm.line_d[i], hi + 2e-3)
        # Uses the corner width: cuts toward the inside of the bends (left turns: +d).
        mid_corner = tm.index_at(STRAIGHT + math.pi * RADIUS / 2)
        self.assertGreater(tm.line_d[mid_corner], .03)

    def test_experience_uses_full_racing_line_step(self):
        """With racing_line on, the line moves up to racing_line_step at once (not 2 cm)."""
        cfg = Config(solo=True, racing_line=True)
        rec = stadium()
        p = np.array([r['pose'] for r in rec])
        small, _ = line_opt.optimize(p, [r['left'] for r in rec], [r['right'] for r in rec], cfg, cfg.line_step)
        big, _ = racing_line(rec, cfg)
        self.assertLess(np.max(np.abs(small[:, :2] - p[:, :2])), .021)
        self.assertGreater(np.max(np.abs(big[:, :2] - p[:, :2])), .04)

    def test_project_roundtrip(self):
        cfg = Config(solo=True)
        tm = TrackModel(stadium(), cfg)
        i, s, d = tm.project(np.array([.5, .06]))
        self.assertAlmostEqual(s, .5, delta=.03)
        self.assertAlmostEqual(d, .06, delta=1e-6)
        self.assertAlmostEqual(tm.signed_ds(tm.length - .1, .1), .2, delta=1e-9)


class OpponentLineTest(unittest.TestCase):
    def test_learns_and_predicts(self):
        m = OpponentLine(5.)
        self.assertEqual(m.predict(1., 1., .03), .03)
        for _ in range(10):
            m.observe(2.02, -.06)
        self.assertAlmostEqual(m.predict(2.01, 1., .03), -.06, delta=.01)


def make(cfg=None):
    cfg = cfg or Config(solo=True, racing_line=True)
    rec = stadium()
    poses, _ = racing_line(rec, cfg)
    return cfg, TrackModel(rec, cfg, line=poses), OvertakePlanner(cfg)


class OvertakePlannerTest(unittest.TestCase):
    def ego(self, tm, s, d=None):
        i = tm.index_at(s)
        return (i, s, tm.line_d[i] if d is None else d)

    def opp(self, tm, s, d, v=.08):
        return dict(i=tm.index_at(s), s=s, d=d, v=v)

    def test_overtake_on_straight_when_whole_pass_fits(self):
        cfg, tm, pl = make()
        e = self.ego(tm, .05)
        # 0.15 vs 0.05 m/s: the pass needs ~1 m, the 1.2 m straight has it.
        p = pl.update(tm, e, self.opp(tm, .35, .07, v=.05), .15, True, 0., .27)
        self.assertEqual(p.state, 'OVERTAKE', p.reason)
        self.assertEqual(p.side, -1)                           # opponent on the left: pass right
        self.assertTrue(p.reason.startswith('START_STRAIGHT'))

    def test_follow_when_pass_would_end_in_the_corner(self):
        cfg, tm, pl = make()
        # Opponent near the end of the straight: the pass would run into the 30 cm bend.
        e = self.ego(tm, .75)
        p = pl.update(tm, e, self.opp(tm, 1.0, .07), .15, True, 0., .97)
        self.assertEqual(p.state, 'FOLLOW')
        self.assertIn('NO_ROOM_AHEAD', p.reason)

    def test_drs_speed_shortens_the_pass(self):
        cfg, tm, pl = make()
        # 0.15 vs 0.07 m/s needs ~1.4 m: more than the straight -> follow.
        e = self.ego(tm, .05)
        self.assertEqual(pl.update(tm, e, self.opp(tm, .30, .07), .15, True, 0., .27).state, 'FOLLOW')
        # With DRS (0.25 m/s) the same pass needs ~0.9 m -> overtake on the straight.
        pl = OvertakePlanner(cfg)
        self.assertEqual(pl.update(tm, e, self.opp(tm, .30, .07), .25, True, 0., .27).state, 'OVERTAKE')

    def test_centred_opponent_on_40cm_straight_cannot_be_passed(self):
        cfg, tm, pl = make()
        p = pl.update(tm, self.ego(tm, .05), self.opp(tm, .35, 0., v=.05), .15, True, 0., .27)
        self.assertEqual(p.state, 'FOLLOW')

    def test_yellow_and_retry(self):
        cfg, tm, pl = make()
        p = pl.update(tm, self.ego(tm, .05), self.opp(tm, .35, .07, v=.05), .15, False, 0., .27)
        self.assertIn('NOT_ALLOWED', p.reason)

    def test_corner_opportunity_when_measured_room_exists(self):
        """Wide (36 cm) bends, opponent on the outside: a pass inside fits -> allowed."""
        cfg = Config(solo=True, racing_line=True)
        rec = stadium(corner_w=.40)
        tm = TrackModel(rec, cfg, line=racing_line(rec, cfg)[0])
        pl = OvertakePlanner(cfg)
        s0 = STRAIGHT + .2
        p = pl.update(tm, (tm.index_at(s0), s0, 0.), dict(i=tm.index_at(s0 + .3), s=s0 + .3, d=-.08, v=.06),
                      .14, True, 0., s0 + .22)
        self.assertEqual(p.state, 'OVERTAKE', p.reason)
        self.assertTrue(p.reason.startswith('START_CORNER'))
        self.assertLessEqual(p.cap, cfg.corner_overtake_speed)
        cfg2 = Config(solo=True, racing_line=True, corner_overtake=False)
        p = OvertakePlanner(cfg2).update(tm, (tm.index_at(s0), s0, 0.), dict(i=tm.index_at(s0 + .3), s=s0 + .3, d=-.08, v=.06),
                                         .14, True, 0., s0 + .22)
        self.assertEqual(p.state, 'FOLLOW')

    def test_corner_follow_matches_its_speed(self):
        cfg, tm, pl = make()
        s0 = STRAIGHT + .3
        p = pl.update(tm, (tm.index_at(s0), s0, 0.), dict(i=tm.index_at(s0 + .20), s=s0 + .20, d=0., v=.10),
                      .14, True, 0., s0 + .2)
        self.assertEqual(p.state, 'FOLLOW')
        self.assertAlmostEqual(p.cap, .10, delta=.02)


def simulate(cfg, tm, v_cap, v_opp, opp_d, s_ego=0., s_opp=.40, T=30., dt=.1):
    """Track-coordinate closed loop: we follow racing line + planner offset with a
    lateral rate limit; the opponent keeps its own line. Returns min gaps etc."""
    pl = OvertakePlanner(cfg)
    d_ego = tm.line_d[tm.index_at(s_ego)]
    ming, minwall, passed, states, offs = 9., 9., None, '', []
    se, so = s_ego, s_opp
    for k in range(int(T / dt)):
        t = k * dt
        i = tm.index_at(se)
        gs = se + .22
        p = pl.update(tm, (i, se, d_ego), dict(i=tm.index_at(so), s=so, d=opp_d, v=v_opp), v_cap, True, t, gs, dt)
        states += p.state[0]
        want = tm.line_d[tm.index_at(gs)] + p.offset
        d_ego += float(np.clip(want - d_ego, -.3 * dt, .3 * dt))       # robot cannot jump sideways
        v = min(v_cap, p.cap) if p.state != 'NONE' else v_cap
        se += v * dt
        so += v_opp * dt
        offs.append(p.offset)
        # Body gap (rectangles aligned with the track): along and across.
        along = tm.signed_ds(se, so)
        ex = max(0., abs(along) - (cfg.front + cfg.rear + OPP) / 2)
        ey = max(0., abs(d_ego - opp_d) - (cfg.width + .12) / 2)
        ming = min(ming, math.hypot(ex, ey) if ex > 0 else ey)
        lo, hi = tm.bounds(tm.index_at(se))
        minwall = min(minwall, hi - d_ego, d_ego - lo)
        if passed is None and along < -(cfg.rear + .0625 + cfg.overtake_merge_clear):
            passed = round(t, 1)
    return dict(min_gap=ming, min_wall_margin=minwall, passed=passed, states=states, final_offset=offs[-1])


OPP = .125


class ClosedLoopTest(unittest.TestCase):
    def test_straight_pass_keeps_5cm_and_returns_to_line(self):
        cfg, tm, _ = make()
        r = simulate(cfg, tm, .15, .06, .07, T=70.)
        self.assertIsNotNone(r['passed'], r['states'])
        self.assertGreaterEqual(r['min_gap'], cfg.robot_gap - 1e-6, r)
        self.assertGreaterEqual(r['min_wall_margin'], -1e-6, r)    # never past the 1 cm wall line
        self.assertAlmostEqual(r['final_offset'], 0., delta=1e-6)  # back on the racing line

    def test_drs_pass_is_quicker(self):
        cfg, tm, _ = make()
        slow = simulate(cfg, tm, .15, .06, .07, T=70.)
        fast = simulate(cfg, tm, .25, .06, .07, T=70.)
        self.assertIsNotNone(fast['passed'])
        self.assertLess(fast['passed'], slow['passed'])
        self.assertGreaterEqual(fast['min_gap'], cfg.robot_gap - 1e-6)

    def test_centred_opponent_never_touched(self):
        cfg, tm, _ = make()
        r = simulate(cfg, tm, .15, .06, 0., T=70.)
        self.assertGreaterEqual(r['min_gap'], cfg.follow_emergency_gap, r)


class SoloDriverRefTest(unittest.TestCase):
    """SoloDriver.step with the lap reference: track-based plan, guide already offset."""

    def run_driver(self, ref_on=True, steps=6):
        from test_solo import obs_of, corridor, box
        from pinky_loop_racer.solo import SoloDriver
        cfg = Config(solo=True, racing_line=True)
        rec = stadium()
        line, _ = racing_line(rec, cfg)
        drv = SoloDriver(cfg)
        d = None
        for k in range(steps):
            t = k * .1
            x = .05 + .15 * t                       # we drive the straight at 0.15
            ox = .40 + .05 * t                      # opponent 0.05 m/s, on the left (+7 cm)
            obs, _ = obs_of(corridor(.20, x0=-.6 - x) + box(ox - x, .07), cfg)
            i = int(np.argmin([abs(r['pose'][0] - (x + .22)) + abs(r['pose'][1]) for r in rec[:60]]))
            base = np.array([rec[i]['pose'][0] - x, line[i][1]])
            ref = dict(records=rec, line=line, k=i, local=np.array([x, 0., 0.]),
                       index=int(round(x / .03)), guide=base) if ref_on else None
            d = drv.step(obs, np.array([x, 0., 0.]), t, .15, .15, True, False,
                         hints=[(ox - x - .0625, .07)], ref=ref)
        return d, base

    def test_overtake_with_reference_offsets_guide_to_the_right(self):
        d, base = self.run_driver()
        self.assertEqual(d.info['mode'], 'racing_line')
        self.assertEqual(d.state, 'OVERTAKE', d.reason)
        self.assertTrue(d.reason.startswith('LINE_'))
        self.assertIsNotNone(d.guide)
        self.assertLess(d.guide[1], base[1] - .01)      # pass on the right (opponent left)
        self.assertGreater(len(d.extra_hits), 0)          # 5 cm virtual points still added

    def test_without_reference_falls_back_to_local(self):
        d, _ = self.run_driver(ref_on=False)
        self.assertEqual(d.info['mode'], 'local')

    def test_bad_reference_falls_back(self):
        from test_solo import obs_of, corridor
        from pinky_loop_racer.solo import SoloDriver
        cfg = Config(solo=True, racing_line=True)
        obs, _ = obs_of(corridor(.20), cfg)
        d = SoloDriver(cfg).step(obs, np.zeros(3), 0., .1, .15, ref=dict(records=[], line=None, k=0,
                                                                          local=np.zeros(3), index=0, guide=None))
        self.assertEqual(d.info['mode'], 'local')


class ExperienceRacingLineTest(unittest.TestCase):
    def test_lap_spoiled_by_opponent_keeps_racing_line_scale(self):
        import tempfile
        from pinky_loop_racer.experience import LineExperience
        with tempfile.TemporaryDirectory() as d:
            e = LineExperience(Config(memory_dir=d, solo=True, racing_line=True, line_learning=True))
            rows = [dict(r, scan=[1.] * 72, clearance=.06, speed=.10, reason='DRIVE') for r in stadium()]
            lap = dict(records=rows, seconds=40., length_m=5.2, start_pose_odom=[0, 0, 0])
            e.accept(lap)
            e.line_job.join()
            e._pick_line()
            self.assertTrue(e.line_info.get('changed'), e.line_info)
            self.assertGreater(e.line_info['step_m'], .2)              # full racing line step
            e.line_used = True
            e.interrupt('OPPONENT_FOLLOW')                              # stuck behind the opponent
            e.progress = 5.
            e.accept(dict(lap, seconds=48.))
            self.assertEqual(e.line_scale, 1.)                          # not blamed on the line
            e.line_used = True
            e.progress = 5.
            e.accept(dict(lap, seconds=48.))                            # slower lap, no opponent
            self.assertEqual(e.line_scale, .5)
            e.close()


if __name__ == '__main__':
    unittest.main()
