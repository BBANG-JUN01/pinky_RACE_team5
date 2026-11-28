import math
import unittest
from pinky_loop_racer.config import Config
from pinky_loop_racer.planning import Plan, heading_guard
from test_solo import corridor, obs_of


class HeadingGuardTest(unittest.TestCase):
    def setUp(self):
        self.cfg = Config()
        self.obs, _ = obs_of(corridor(.20), self.cfg)

    def test_turning_further_away_from_the_track_is_replaced_by_turning_back(self):
        p = heading_guard(Plan(.1, -.6, 'DRIVE'), math.radians(70), self.obs, self.cfg)
        self.assertEqual(p.reason, 'HEADING_GUARD_TURN')
        self.assertGreater(p.w, 0.)
        self.assertEqual(p.v, 0.)

    def test_small_error_or_turning_back_is_untouched(self):
        p0 = Plan(.1, -.6, 'DRIVE')
        self.assertIs(heading_guard(p0, math.radians(30), self.obs, self.cfg), p0)
        p1 = Plan(.1, .6, 'DRIVE')
        self.assertIs(heading_guard(p1, math.radians(70), self.obs, self.cfg), p1)
        self.assertIs(heading_guard(p0, None, self.obs, self.cfg), p0)
