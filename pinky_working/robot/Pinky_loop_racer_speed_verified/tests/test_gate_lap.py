"""Marker gate, gate-crossing laps, ICP heading re-localisation, line optimiser, line learning."""
import math, tempfile, unittest
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.gate import MarkerGate
from pinky_loop_racer.lap_observer import MarkerLapObserver
from pinky_loop_racer.geometry import relative, compose, transform, wrap
from pinky_loop_racer import line

def base_of(world_xy, robot):
    return relative(np.array([*world_xy, 0.]), robot)[:2]

class GateTest(unittest.TestCase):
    def cfg(self): return Config(lap_source='marker')

    def test_pair_gives_midpoint_and_travel_direction(self):
        g = MarkerGate(self.cfg()); robot = np.array([0., 0., 0.])
        for k in range(4):
            g.observe(0, base_of((.5, .15), robot), robot, k * .1); g.observe(1, base_of((.5, -.15), robot), robot, k * .1)
        p = g.pose(); self.assertTrue(np.allclose(p[:2], [.5, 0.], atol=1e-9)); self.assertAlmostEqual(p[2], 0., places=9)
        self.assertAlmostEqual(g.half_width, .15)
        # Same markers seen while heading the other way still give the first travel direction.
        g2 = MarkerGate(self.cfg()); r2 = np.array([1., 0., math.pi])
        for k in range(3):
            g2.observe(0, base_of((.5, .15), r2), r2, k * .1); g2.observe(1, base_of((.5, -.15), r2), r2, k * .1)
        self.assertAlmostEqual(abs(wrap(g2.pose()[2] - math.pi)), 0., places=9)

    def test_single_marker_moves_gate_rigidly_and_outliers_rejected(self):
        g = MarkerGate(self.cfg()); robot = np.zeros(3)
        for k in range(3):
            g.observe(0, base_of((.5, .15), robot), robot, k * .1); g.observe(1, base_of((.5, -.15), robot), robot, k * .1)
        for k in range(3): g.observe(0, base_of((.53, .15), robot), robot, 10 + k * .1)   # new visit, one marker
        self.assertTrue(np.allclose(g.pose()[:2], [.53, 0.], atol=1e-9))
        for k in range(3):   # a pair 1 m wide is not the same gate
            g.observe(0, base_of((.5, .6), robot), robot, 20 + k * .1); g.observe(1, base_of((.5, -.4), robot), robot, 20 + k * .1)
        self.assertGreater(g.rejected, 0); self.assertAlmostEqual(g.half_width, .15)

    def test_far_and_unknown_ids_ignored(self):
        g = MarkerGate(self.cfg())
        self.assertFalse(g.observe(5, [.4, 0], np.zeros(3), 0.))
        self.assertFalse(g.observe(0, [3., 0], np.zeros(3), 0.))

    def test_icp_removes_heading_drift(self):
        rng = np.random.default_rng(1)
        walls = np.vstack([np.column_stack((np.linspace(-1, 1.5, 200), np.full(200, .2))),
                           np.column_stack((np.linspace(-1, 1.5, 200), np.full(200, -.2))),
                           np.column_stack((np.full(80, 1.5), np.linspace(-.2, .2, 80))),
                           np.column_stack((np.linspace(.6, .8, 40), np.full(40, -.12)))])   # a feature
        def hits(robot):
            return np.array([relative(np.array([*w, 0.]), robot)[:2] for w in walls]) + rng.normal(0, .002, (len(walls), 2))
        g = MarkerGate(self.cfg()); robot = np.array([.3, .02, .05])
        for k in range(3):
            g.observe(0, base_of((.5, .2), robot), robot, k * .1); g.observe(1, base_of((.5, -.2), robot), robot, k * .1)
        self.assertTrue(g.remember_scan(hits(robot), robot))
        # A lap later the odometry heading has drifted by 8 deg; only one marker is seen.
        drift = math.radians(8.)
        true_robot = np.array([.32, -.01, -.03])
        odom_robot = compose(np.array([0, 0, drift]), true_robot)
        for k in range(3): g.observe(0, base_of(transform(np.array([[.5, .2]]), np.array([0, 0, drift]))[0], odom_robot), odom_robot, 30 + k * .1)
        corrected = g.relocalize(hits(true_robot), odom_robot)
        self.assertIsNotNone(corrected, g.last_icp)
        self.assertLess(abs(wrap(corrected[2] - drift)), math.radians(1.), (math.degrees(corrected[2]), g.last_icp))

    def test_start_gate_from_grid_pose_and_lidar_fixes_position_drift(self):
        """Start ON the line: line = nose of the grid pose; later the walls fix odometry drift
        in position as well as heading (no markers needed)."""
        rng = np.random.default_rng(2)
        walls = np.vstack([np.column_stack((np.linspace(-1, .7, 200), np.full(200, .25))),
                           np.column_stack((np.linspace(-1, .7, 200), np.full(200, -.25))),
                           np.column_stack((np.full(80, .7), np.linspace(-.25, .25, 80))),       # end-of-straight wall
                           np.column_stack((np.linspace(-.6, -.4, 40), np.full(40, -.18)))])
        def hits(robot):
            return np.array([relative(np.array([*w, 0.]), robot)[:2] for w in walls]) + rng.normal(0, .002, (len(walls), 2))
        cfg = self.cfg(); g = MarkerGate(cfg); grid = np.array([0., 0., 0.])
        self.assertTrue(g.set_start(grid, cfg.front, hits(grid)))
        np.testing.assert_allclose(g.pose(), [cfg.front, 0., 0.], atol=1e-9)
        self.assertEqual((g.mode, g.locked, g.half_width), ('start', True, MarkerGate.START_HALF))
        g.observe(0, base_of((.5, .1), grid), grid, 0.); g.observe(0, base_of((.5, .1), grid), grid, .1)
        np.testing.assert_allclose(g.pose(), [cfg.front, 0., 0.], atol=1e-9)        # markers do not move it
        # Laps later: odometry is off by 0.2 m along the track and 6 deg in heading.
        err = np.array([.2, -.05, math.radians(12.)])
        true_robot = np.array([-.25, .03, .04]); odom_robot = compose(err, true_robot)
        corrected = g.relocalize(hits(true_robot), odom_robot)
        self.assertIsNotNone(corrected, g.last_icp)
        truth = compose(err, np.array([cfg.front, 0., 0.]))   # true line seen in the drifted odom frame
        self.assertLess(np.linalg.norm(corrected[:2] - truth[:2]), .02, (corrected, truth, g.last_icp))
        self.assertLess(abs(wrap(corrected[2] - truth[2])), math.radians(1.))

class MarkerLapTest(unittest.TestCase):
    def drive(self, obs, gate, path, t0=0.):
        events = []
        for i, p in enumerate(path):
            e = obs.update(p, np.ones(72), None, t0 + i * .1, .2, .05, 'DRIVE', False, i + int(t0 * 10),
                           gate=gate, gate_half_width=.2, lateral=(.15, .15))
            if e: events.append(e)
        return events

    def test_crossing_counted_when_relocalised_line_jumps_behind_robot(self):
        """Field test 11-27: lidar re-localisation moved the line ~0.2 m back past the robot on
        the approach; the crossing must still count (it was missed every lap)."""
        obs = MarkerLapObserver(Config(lap_source='marker'))
        def step(i, x, gx):
            return obs.update(np.array([x, 0., 0.]), np.ones(72), None, i * .1, .15, .1, 'DRIVE', False, i,
                              gate=np.array([gx, 0., 0.]), gate_half_width=.2, lateral=(.15, .15))
        self.assertIsNone(step(0, -.30, 0.))
        self.assertIsNone(step(1, -.25, 0.))
        e = step(2, -.20, -.40)          # line jumps 0.4 m back: we are now past it
        self.assertEqual((e or {}).get('event'), 'LAP_START')

    def loop(self, n=200, r=.7, laps=2):
        t = np.linspace(0, 2 * math.pi * laps, n * laps, endpoint=False)
        # circle through the origin heading +x (counter-clockwise), starting before the gate
        t = t - .15
        return np.column_stack((r * np.sin(t), r - r * np.cos(t), t))

    def test_laps_counted_between_crossings_any_direction(self):
        for direction in (1, -1):
            with tempfile.TemporaryDirectory() as d:
                obs = MarkerLapObserver(Config(memory_dir=d, lap_source='marker'))
                path = self.loop(); path[:, 1] *= direction; path[:, 2] *= direction
                gate = np.array([0., 0., 0.])
                ev = self.drive(obs, gate, path)
                kinds = [e['event'] for e in ev]
                self.assertEqual(kinds[0], 'LAP_START'); self.assertEqual(kinds.count('LAP_COMPLETE'), 1, kinds)
                self.assertEqual(obs.last['recognition'], 'ARUCO_GATE')
                self.assertAlmostEqual(obs.last['seconds'], 20., delta=.25)

    def test_no_lap_without_gate_and_short_crossing_restarts(self):
        with tempfile.TemporaryDirectory() as d:
            obs = MarkerLapObserver(Config(memory_dir=d, lap_source='marker'))
            self.assertEqual(self.drive(obs, None, self.loop()), [])
            obs = MarkerLapObserver(Config(memory_dir=d, lap_source='marker'))
            back_forth = [np.array([x, 0., 0.]) for x in np.linspace(-.3, .3, 30)]
            ev = self.drive(obs, np.zeros(3), back_forth)
            self.assertEqual([e['event'] for e in ev], ['LAP_START'])   # out and back is not a lap

class LineTest(unittest.TestCase):
    def test_reduces_curvature_within_bounds(self):
        cfg = Config(); n = 160; t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        # square-ish loop with sharp corners inside a 0.40 m lane
        sq = np.column_stack((np.clip(1.2 * np.cos(t), -.6, .6), np.clip(1.2 * np.sin(t), -.6, .6)))
        poses = np.column_stack((sq, np.zeros(n)))
        left = np.full(n, .2); right = np.full(n, .2)
        new, info = line.optimize(poses, left, right, cfg, .02)
        self.assertTrue(info['changed']); self.assertLess(info['curvature_after'], info['curvature_before'])
        shift = np.linalg.norm(new[:, :2] - sq, axis=1); self.assertLessEqual(shift.max(), .02 + 1e-6)
        # no room: a lane only as wide as the robot plus margins does not move
        tight = .5 * cfg.width + cfg.clearance + cfg.line_margin
        new2, info2 = line.optimize(poses, np.full(n, tight), np.full(n, tight), cfg, .02)
        self.assertLess(np.abs(new2[:, :2] - sq).max(), 1e-3)

class LineExperienceTest(unittest.TestCase):
    def lap(self, seconds, speed=.12, reason='DRIVE'):
        n = 60; t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        rows = [dict(pose=[.5 * math.sin(a), .5 - .5 * math.cos(a), a], t=i * seconds / n, speed=speed, clearance=.05,
                     reason=reason, scan=[1.] * 72, visual=None, camera_ok=False, left=.15, right=.15) for i, a in enumerate(t)]
        return dict(records=rows, seconds=seconds, length_m=3.1, start_pose_odom=[0, 0, 0])

    def test_speed_grows_and_reference_replaced_only_when_faster(self):
        from pinky_loop_racer.experience import LineExperience
        with tempfile.TemporaryDirectory() as d:
            cfg = Config(memory_dir=d, lap_source='marker', line_learning=True, speed_step=.2)
            e = LineExperience(cfg); e.accept(self.lap(30.)); e.line_job.join()
            self.assertEqual(e.event, 'REFERENCE_ACCEPTED'); self.assertAlmostEqual(max(e.data['caps']), .144)
            e.progress = 3.; e.accept(self.lap(31.)); e.line_job.join()      # slower: kept, caps still grow
            self.assertEqual(e.event, 'LAP_NOT_IMPROVED'); self.assertEqual(e.data['seconds'], 30.)
            self.assertAlmostEqual(max(e.data['caps']), .1728)
            e.progress = 3.; e.accept(self.lap(25.)); e.line_job.join()
            self.assertEqual(e.event, 'REFERENCE_ACCEPTED'); self.assertEqual(e.data['seconds'], 25.)
            self.assertLessEqual(max(e.data['caps']), cfg.max_speed)
            self.assertEqual(e.data['frame'], 'marker_gate'); e.close()
            # a lidar-mode run must not load the marker-frame reference
            e2 = LineExperience(Config(memory_dir=d, lap_source='lidar', line_learning=True))
            self.assertIsNone(e2.data); e2.close()

if __name__ == '__main__': unittest.main()


class SingleMarkerGateTest(unittest.TestCase):
    def test_gate_from_one_marker_then_other_learned(self):
        cfg = Config(lap_source='marker'); g = MarkerGate(cfg); robot = np.array([0., 0., .1])
        for k in range(5): g.observe(1, base_of((.5, -.15), robot), robot, k * .1)
        self.assertIsNone(g.pose())                                   # not enough sightings yet
        g.observe(1, base_of((.5, -.15), robot), robot, .6)
        p = g.pose(); self.assertEqual(g.mode, 'single')
        self.assertTrue(np.allclose(p[:2], [.5, -.15])); self.assertAlmostEqual(p[2], .1)
        self.assertEqual(g.half_width, MarkerGate.SINGLE_HALF)
        g.lock()
        # next lap: both visible -> marker 0 learned in the locked single-marker frame
        for k in range(3):
            g.observe(0, base_of((.5, .15), robot), robot, 10 + k * .1); g.observe(1, base_of((.5, -.15), robot), robot, 10 + k * .1)
        self.assertEqual(g.mode, 'single'); self.assertIn(0, g.offsets)
        # a later lap where only marker 0 is visible still moves the gate (odometry shifted by 4 cm)
        for k in range(3): g.observe(0, base_of((.54, .15), robot), robot, 20 + k * .1)
        self.assertTrue(np.allclose(g.pose()[:2], [.54, -.15], atol=1e-9))

    def test_pair_before_lock_replaces_single(self):
        cfg = Config(lap_source='marker'); g = MarkerGate(cfg); robot = np.zeros(3)
        for k in range(6): g.observe(1, base_of((.5, -.15), robot), robot, k * .1)
        self.assertEqual(g.mode, 'single')
        for k in range(3): g.observe(0, base_of((.5, .15), robot), robot, .7 + k * .1)
        self.assertEqual(g.mode, 'pair'); self.assertTrue(np.allclose(g.pose()[:2], [.5, 0.]))


class PersistenceTest(unittest.TestCase):
    def test_learned_lap_survives_restart_and_lower_max_speed(self):
        from pinky_loop_racer.experience import LineExperience
        with tempfile.TemporaryDirectory() as d:
            mk = lambda ms: Config(memory_dir=d, lap_source='marker', line_learning=True, speed_step=.2, max_speed=ms)
            e = LineExperience(mk(.20)); lap = LineExperienceTest().lap
            e.accept(lap(30.)); e.line_job.join()
            for s in (29., 28.):
                e.progress = 3.; e.accept(lap(s)); e.line_job.join()
            best, caps = e.data['seconds'], list(e.data['caps']); e.close()
            self.assertEqual(best, 28.); self.assertAlmostEqual(max(caps), .20)
            e2 = LineExperience(mk(.20))                     # next run: same best lap and caps
            self.assertEqual(e2.data['seconds'], 28.); self.assertEqual(e2.active_caps, caps); e2.close()
            e3 = LineExperience(mk(.15))                     # slower setting: kept, caps limited
            self.assertIsNotNone(e3.data); self.assertAlmostEqual(max(e3.active_caps), .15); e3.close()
