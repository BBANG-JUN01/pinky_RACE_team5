"""Race integration (plan v2): race rules, race/limit in planner and guard,
relative topic names for two robots, OpenCV 4.6 ArUco compatibility."""
import ast
import json
import math
import tempfile
import time
import unittest
from unittest import mock
from pathlib import Path
from types import SimpleNamespace as NS

import fake_ros
FAKE = fake_ros.install()

from pinky_loop_racer.config import Config
from pinky_loop_racer.race_rules import RaceRules, RaceConfig, race_cap
from pinky_loop_racer import markers

ROOT = Path(__file__).resolve().parents[1]


def ready(rules, now=0.):
    """Manager says RACING, start light went IDLE -> GO."""
    rules.feed('race_state', {'race_id': 'r1', 'phase': 'STARTING', 'me': {}}, now)
    rules.feed('start_light', {'state': 'IDLE'}, now)
    rules.feed('start_light', {'state': 'GO'}, now)
    rules.feed('race_state', {'race_id': 'r1', 'phase': 'RACING', 'me': {}}, now)
    return rules


class RaceRulesTest(unittest.TestCase):
    def test_holds_until_start_light_go(self):
        r = RaceRules()
        r.feed('race_state', {'race_id': 'r1', 'phase': 'STARTING', 'me': {}}, 0.)
        out = r.evaluate(.1)
        self.assertEqual(out['cap'], 0.)
        self.assertIn('WAIT_START_LIGHT', out['reasons'])
        r.feed('start_light', {'state': 'COUNTING'}, .1)
        r.feed('start_light', {'state': 'GO'}, .2)
        self.assertEqual(r.evaluate(.3)['cap'], .15)

    def test_leftover_go_is_not_a_start(self):
        r = RaceRules()
        r.feed('race_state', {'race_id': 'r1', 'phase': 'STARTING', 'me': {}}, 0.)
        r.feed('start_light', {'state': 'GO'}, 0.)       # latched GO from an earlier test
        self.assertFalse(r.evaluate(.1)['go'])

    def test_go_ignored_before_operator_start(self):
        r = RaceRules()
        r.feed('race_state', {'race_id': 'r1', 'phase': 'PREPARING', 'me': {}}, 0.)
        r.feed('start_light', {'state': 'IDLE'}, 0.)
        r.feed('start_light', {'state': 'GO'}, 0.)
        self.assertFalse(r.go)

    def test_person_input_removed(self):
        r = ready(RaceRules())
        self.assertEqual(r.evaluate(.1)['cap'], .15)
        r.feed('person_stop', {'state': 'STOP'}, .2)       # user 11-27: no person detection
        self.assertEqual(r.evaluate(.3)['cap'], .15)

    def test_red_is_latched_until_new_race(self):
        r = ready(RaceRules())
        r.feed('flag', {'race_flag': 'RED'}, .1)
        r.feed('flag', {'race_flag': 'NORMAL'}, .2)
        out = r.evaluate(.3)
        self.assertEqual(out['cap'], 0.)
        self.assertEqual(out['reason'], 'RED_FLAG')
        r.feed('race_state', {'race_id': 'r2', 'phase': 'IDLE', 'me': {}}, .4)
        self.assertFalse(r.red)

    def test_manager_abort_is_red(self):
        r = ready(RaceRules())
        r.feed('race_state', {'race_id': 'r1', 'phase': 'ABORTED', 'me': {}}, .1)
        self.assertEqual(r.evaluate(.2)['reason'], 'RED_FLAG')

    def test_yellow_half_speed_latched_until_green(self):
        r = ready(RaceRules())
        r.feed('racer_status', {'overtake_room': True}, .1)
        self.assertTrue(r.evaluate(.1)['overtake'])
        r.feed('flag', {'race_flag': 'YELLOW'}, .1)
        out = r.evaluate(.2)
        self.assertEqual((out['cap'], out['overtake']), (.075, False))     # 0.15 / 2, no overtaking
        out = r.evaluate(5.)                                                 # vision lost: keep yellow
        self.assertIn('YELLOW', out['reasons'])
        r.feed('flag', {'race_flag': 'NORMAL', 'reason': 'green_clears_yellow'}, 5.)
        self.assertEqual(r.evaluate(5.1)['cap'], .15)

    def test_red_beats_everything(self):
        r = ready(RaceRules())
        r.feed('flag', {'race_flag': 'YELLOW'}, .1)
        r.feed('flag', {'race_flag': 'RED'}, .1)
        self.assertEqual(r.evaluate(.2)['reason'], 'RED_FLAG')

    def test_opponent_follow_only_where_no_overtaking(self):
        r = ready(RaceRules())
        r.feed('lead_policy', {'action': 'FOLLOW', 'kind': 'OPPONENT'}, .1)
        r.feed('racer_status', {'overtake_room': True}, .1)                 # main straight: pass it
        self.assertEqual(r.evaluate(.2)['cap'], .15)
        r.feed('racer_status', {'overtake_room': False}, .2)                # corner: the racer's own
        out = r.evaluate(.3)                                                # lidar follow keeps the gap and
        self.assertEqual(out['cap'], .15)                                   # takes an opening if one appears
        self.assertFalse(out['overtake'])
        self.assertTrue(out['overtake_allowed'])
        r.feed('racer_status', {'overtake_room': True}, .3)
        r.feed('flag', {'race_flag': 'YELLOW'}, .3)                         # yellow: no passing
        out = r.evaluate(.4)
        self.assertAlmostEqual(out['cap'], .075)
        self.assertFalse(out['overtake_allowed'])
        r.feed('lead_policy', {'action': 'EMERGENCY'}, .4)
        self.assertEqual(r.evaluate(.5)['reason'], 'LEAD_EMERGENCY')

    def test_checkered_last_lap_then_slow_to_stop(self):
        r = ready(RaceRules(RaceConfig(checker_min_s=5., finish_stop_m=1.)))
        r.feed('flag', {'race_flag': 'CHECKERED'}, 10.)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 2, 'stamp': 11.}, 11.)  # flag at the gate
        self.assertEqual(r.evaluate(11.1)['cap'], .15)                     # keeps racing the last lap
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 3, 'stamp': 40.}, 40.)
        r.feed('lap_state', {'travelled_m': .5}, 40.)
        out = r.evaluate(40.1)
        self.assertEqual(out['reason'], 'FINISH_SLOWDOWN')
        self.assertAlmostEqual(out['cap'], .075)
        r.feed('lap_state', {'travelled_m': 1.0}, 40.2)
        self.assertEqual(r.evaluate(40.3)['reason'], 'FINISHED')

    def test_checkered_seen_before_line_needs_most_of_a_lap(self):
        # 0.15 m/s, flag beside the line seen ~1.2 m (8 s) before it: that crossing is not the finish.
        r = ready(RaceRules())
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 1, 'stamp': 10.}, 10.)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 2, 'stamp': 35.}, 35.)   # 25 s lap
        r.feed('flag', {'race_flag': 'CHECKERED'}, 52.)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 3, 'stamp': 60.}, 60.)   # 8 s later
        self.assertFalse(r.finished)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 4, 'stamp': 85.}, 85.)
        self.assertTrue(r.finished)

    def test_yellow_not_cleared_by_detector_restart(self):
        r = ready(RaceRules())
        r.feed('flag', {'race_flag': 'YELLOW'}, .1)
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': None, 'reason': 'start'}, .2)   # restarted FSM
        self.assertIn('YELLOW', r.evaluate(.3)['reasons'])
        r.feed('flag', {'race_flag': 'NORMAL', 'flag': 'green', 'reason': 'green_clears_yellow'}, .7)
        self.assertNotIn('YELLOW', r.evaluate(.8)['reasons'])

    def test_checkered_from_other_robot(self):
        r = ready(RaceRules(RaceConfig(checker_min_s=0.)))
        r.feed('race_state', {'race_id': 'r1', 'phase': 'RACING', 'checker': True, 'me': {}}, 1.)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 1, 'stamp': 2.}, 2.)
        self.assertTrue(r.evaluate(2.1)['finished'])

    def test_finish_penalty_safety_car(self):
        for me, sc, reason, cap in [({'penalty_s': 3}, False, 'PENALTY', 0.),
                                    ({'stop': True}, False, 'OPERATOR_STOP', 0.), ({}, True, 'SAFETY_CAR', .10)]:
            r = ready(RaceRules())
            r.feed('race_state', {'race_id': 'r1', 'phase': 'RACING', 'sc': sc, 'me': me}, .1)
            out = r.evaluate(.2)
            self.assertEqual((out['reason'], out['cap']), (reason, cap))
        r = ready(RaceRules())                                               # manager finish, no lap_state: stop
        r.feed('race_state', {'race_id': 'r1', 'phase': 'RACING', 'me': {'finished': True}}, .1)
        self.assertEqual(r.evaluate(.2)['reason'], 'FINISHED')

    def test_race_cap_contract(self):
        loose, strict = Config(), Config(race_limit_required=True)
        self.assertIsNone(race_cap(None, 0., 10., loose))                     # solo driving unchanged
        self.assertEqual(race_cap(None, 0., 10., strict), (0., 'RACE_LIMIT_STALE', False))
        self.assertEqual(race_cap({'cap': .1, 'reason': 'YELLOW'}, 9.9, 10., strict), (.1, 'YELLOW', False))
        self.assertEqual(race_cap({'cap': 1.0}, 9.9, 10., strict)[0], .15)      # normal: never above base_speed
        self.assertEqual(race_cap({'cap': 1.0, 'drs': True}, 9.9, 10., strict)[0], .25)   # DRS: up to max_speed
        for bad in [{'cap': float('nan')}, {'cap': -1}, {'cap': None}, {'cap': 'x'}]:
            self.assertEqual(race_cap(bad, 9.9, 10., strict)[0], 0.)
        self.assertEqual(race_cap({'cap': .2}, 9.0, 10., strict)[0], 0.)        # stale

    def test_base_speed_and_drs(self):
        r = ready(RaceRules(RaceConfig(drs_zone_m=1.5)))
        out = r.evaluate(.1)
        self.assertEqual((out['cap'], out['drs']), (.15, False))
        ev = {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 1, 'stamp': 30.}
        r.feed('lap', ev, .1)
        key = ['LAP_COMPLETE', 's', 1, 30.]
        r.feed('race_state', {'race_id': 'r1', 'phase': 'RACING', 'me': {'drs_eligible': True, 'drs_key': key}}, .1)
        r.feed('lap_state', {'travelled_m': .4}, .1)
        out = r.evaluate(.2)
        self.assertEqual((out['cap'], out['reason'], out['drs']), (.25, 'DRS', True))
        r.feed('lap_state', {'travelled_m': 1.6}, .2)                       # end of the straight
        self.assertEqual(r.evaluate(.3)['cap'], .15)
        r.feed('lap_state', {'travelled_m': .4}, .3)
        r.feed('lap', {'event': 'LAP_COMPLETE', 'session': 's', 'lap': 2, 'stamp': 60.}, .3)
        self.assertFalse(r.evaluate(.4)['drs'])                             # old grant, new crossing
        r.feed('lap', ev, .4)
        r.feed('flag', {'race_flag': 'YELLOW'}, .4)                         # any limit switches DRS off
        out = r.evaluate(.5)
        self.assertEqual((out['cap'], out['drs']), (.075, False))
        with self.assertRaises(ValueError):
            Config(base_speed=.3).validate()

    def test_race_config_validation(self):
        with self.assertRaises(ValueError):
            RaceConfig(input_timeout=0.).validate()
        with self.assertRaises(ValueError):
            RaceConfig(yellow_factor=-1).validate()
        with self.assertRaises(ValueError):
            RaceConfig(finish_stop_m=0).validate()


class ArucoCompatTest(unittest.TestCase):
    def test_old_api_uses_create(self):
        made = []
        old = NS(aruco=NS(DetectorParameters_create=lambda: made.append('create') or 'P',
                          DetectorParameters=lambda: made.append('ctor') or 'Q'))
        self.assertEqual(markers.detector_parameters(old), 'P')
        new = NS(aruco=NS(ArucoDetector=object, DetectorParameters=lambda: 'Q'))
        self.assertEqual(markers.detector_parameters(new), 'Q')
        self.assertEqual(made, ['create'])

    def test_real_opencv_detector_does_not_crash(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest('no cv2')
        if not hasattr(cv2, 'aruco'):
            self.skipTest('no cv2.aruco')
        m = markers.MarkerEstimator(Config())
        m.process(np.zeros((120, 160, 3), np.uint8))


class TopicNamesTest(unittest.TestCase):
    """Two robots: every ROS name must be relative (namespace / remap apply)."""
    FILES = ['node.py', 'guard.py', 'camera_node.py', 'race_bridge.py']
    CALLS = {'create_publisher', 'create_subscription', 'create_service', 'count_publishers', 'count_subscribers',
             'get_publishers_info_by_topic'}

    def test_no_absolute_topic_literals(self):
        bad = []
        for f in self.FILES:
            tree = ast.parse((ROOT / 'pinky_loop_racer' / f).read_text())
            for n in ast.walk(tree):
                if isinstance(n, ast.Call) and getattr(n.func, 'attr', None) in self.CALLS:
                    for a in n.args:
                        if isinstance(a, ast.Constant) and isinstance(a.value, str) and a.value.startswith('/'):
                            bad.append(f'{f}:{n.lineno} {a.value}')
        self.assertEqual(bad, [])

    def test_default_topics_relative(self):
        c = Config()
        for k in ('scan_topic', 'odom_topic', 'cmd_vel_topic'):
            self.assertFalse(getattr(c, k).startswith('/'))
        with self.assertRaises(ValueError):
            Config(cmd_vel_topic='').validate()


class CamPubCopyTest(unittest.TestCase):
    def test_tools_copy_matches_vision(self):
        vision = ROOT.parents[1] / 'vision' / 'pinky_project_vision' / 'robot' / 'pinky_cam_pub.py'
        if not vision.exists():
            self.skipTest('vision folder not next to drive')
        self.assertEqual((ROOT / 'tools' / 'pinky_cam_pub.py').read_text(), vision.read_text())


class OvertakeRoomTest(unittest.TestCase):
    def test_main_straight_vs_corner(self):
        from pinky_loop_racer.node import overtake_room
        c = Config()
        # 40 cm straight: 1 + 12 + 5 + 12 + 1 = 31 cm fits; 30 cm corner does not.
        self.assertTrue(overtake_room(NS(lateral_free=lambda: (.20, .20)), c))
        self.assertFalse(overtake_room(NS(lateral_free=lambda: (.15, .15)), c))


@unittest.skipUnless(FAKE, 'real rclpy present: node tests use the fake ROS layer')
class NodeLevelTest(unittest.TestCase):
    def setUp(self):
        fake_ros.Node.overrides = {}

    def tearDown(self):
        fake_ros.Node.overrides = {}

    def test_guard_topics_and_race_hold(self):
        from pinky_loop_racer import guard as G
        fake_ros.Node.overrides = {'race_limit_required': True}
        g = G.Guard()
        self.assertIn('cmd_vel', g.publishers)
        self.assertIn('race/limit', g.subscriptions)
        self.assertIn('loop/run', g.services)
        g.enabled = True
        g.fault = lambda: ''
        g.command = NS(twist=NS(linear=NS(x=.2), angular=NS(z=.4)))
        # No race/limit at all -> hold, still armed
        g.tick()
        self.assertTrue(g.enabled)
        self.assertTrue(g.reason.startswith('RACE_HOLD'))
        self.assertEqual(g.publishers['cmd_vel'].sent[-1].linear.x, 0.)
        # Person STOP from race_bridge -> hold
        g.race_cb(fake_ros.sys.modules['std_msgs.msg'].String(data=json.dumps({'cap': 0., 'reason': 'PERSON_STOP'})))
        g.tick()
        self.assertEqual(g.reason, 'RACE_HOLD:PERSON_STOP')

    def test_guard_caps_speed_and_keeps_curvature(self):
        from pinky_loop_racer import guard as G
        g = G.Guard()
        g.enabled = True
        g.fault = lambda: ''
        g.command = NS(twist=NS(linear=NS(x=.2), angular=NS(z=.4)))
        g.odom = NS(twist=NS(twist=NS(linear=NS(x=.1), angular=NS(z=0.))), header=NS(stamp=NS(sec=0, nanosec=0)))
        g.scan = NS(header=NS(stamp=NS(sec=0, nanosec=0)))
        seen = []
        stubs = dict(slew=lambda prev, target, dt, cfg: seen.append(target) or target, scan_data=lambda m: None,
                     Observation=lambda *a, **k: NS(check=lambda *a, **k: (True, '', .1)),
                     rollout=lambda *a, **k: None, ros_now=lambda n: 0., stamp=lambda m: 0.)
        g.race_cb(fake_ros.sys.modules['std_msgs.msg'].String(data=json.dumps({'cap': .1, 'reason': 'YELLOW'})))
        with mock.patch.multiple(G, **stubs):
            g.tick()
        self.assertEqual(g.reason, 'DRIVING')
        v, w = seen[-1]
        self.assertAlmostEqual(v, .1)
        self.assertAlmostEqual(w / v, 2.0)          # same arc as the planner asked for
        # No race limit (solo): normal top speed 0.15; DRS lets 0.2 through.
        g.race_limit = None
        with mock.patch.multiple(G, **stubs):
            g.tick()
        self.assertAlmostEqual(seen[-1][0], .15)
        g.race_cb(fake_ros.sys.modules['std_msgs.msg'].String(data=json.dumps({'cap': .25, 'reason': 'DRS', 'drs': True})))
        with mock.patch.multiple(G, **stubs):
            g.tick()
        self.assertAlmostEqual(seen[-1][0], .2)

    def test_guard_late_command_holds_then_disarms(self):
        from pinky_loop_racer import guard as G
        g = G.Guard()
        g.enabled = True
        g.fault = lambda: 'COMMAND_TIMEOUT'
        g.command = NS()
        g.command_rx = time.monotonic() - .4           # late, inside the grace period
        g.tick()
        self.assertTrue(g.enabled)
        self.assertEqual(g.reason, 'COMMAND_LATE_HOLD')
        g.command_rx = time.monotonic() - 5.
        g.tick()
        self.assertFalse(g.enabled)

    def test_racer_and_camera_and_bridge_construct(self):
        from pinky_loop_racer import node as N, camera_node as C, race_bridge as B
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'lap_source': 'marker',
                                       'camera_topic': 'camera/image_raw/compressed'}
            r = N.Racer()
            for t in ('scan', 'odom', 'loop/markers', 'race/limit', 'loop/armed'):
                self.assertIn(t, r.subscriptions)
            self.assertIn('loop/candidate', r.publishers)
            cam = C.CameraNode()
            try:
                # Topic mode: subscribed at once, never opens the camera device.
                self.assertIn('camera/image_raw/compressed', cam.subscriptions)
                time.sleep(.3)
                self.assertIsNone(cam.cap)
            finally:
                cam.close()
            b = B.RaceBridge()
            self.assertIn('race/limit', b.publishers)
            for t in ('vision/start_light', 'vision/flag', 'race/lead_policy', 'race/state'):
                self.assertIn(t, b.subscriptions)
            b.tick()
            out = json.loads(b.publishers['race/limit'].sent[-1].data)
            self.assertEqual(out['cap'], 0.)                 # nothing seen yet: hold
            r.experience.close()
            r.lap_writer.close()

    def test_racer_race_hold_keeps_lap(self):
        from pinky_loop_racer import node as N
        with tempfile.TemporaryDirectory() as d:
            fake_ros.Node.overrides = {'memory_dir': d, 'race_limit_required': True}
            r = N.Racer()
            calls = []
            r.memory.invalidate = lambda why: calls.append(why)
            r.race_limit = {'cap': 0., 'reason': 'PERSON_STOP'}
            r.race_limit_rx = time.monotonic()
            # Fresh sensors, valid odom: stub the parts that need real scans.
            stubs = dict(fresh=lambda *a: True, velocity=lambda m: (0., 0.), scan_data=lambda m: NS(stamp=0.),
                         ros_now=lambda n: 0., Observation=lambda *a: NS(age=0., hits=[]),
                         odom_pose=lambda m: __import__('numpy').zeros(3))
            patch = mock.patch.multiple(N, **stubs)
            patch.start()
            self.addCleanup(patch.stop)
            r.local.update = lambda *a: __import__('numpy').zeros(3)
            r.local.reset_detected = False
            r.odom = NS(header=NS(stamp=NS(sec=0, nanosec=0)))
            r.scan = object()
            r.control()
            st = json.loads(r.publishers['loop/status'].sent[-1].data)
            self.assertEqual((st['reason'], st['race_reason']), ('RACE_HOLD', 'PERSON_STOP'))
            self.assertEqual(r.publishers['loop/candidate'].sent[-1].twist.linear.x, 0.)
            self.assertEqual(calls, [])                         # lap timing not thrown away
            r.experience.close()
            r.lap_writer.close()


if __name__ == '__main__':
    unittest.main()
