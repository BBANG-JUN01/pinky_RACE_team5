import unittest
import numpy as np
from pinky_loop_racer.match_hold import MatchHold


class MatchHoldTest(unittest.TestCase):
    def test_short_dropout_keeps_last_guide_fixed_in_world_and_cap(self):
        h = MatchHold(.6)
        g, c, held = h.update(True, np.array([.3, 0.]), .144, np.zeros(3), 0.)
        self.assertFalse(held)
        g, c, held = h.update(False, np.array([.2, .1]), .12, np.array([.1, 0., 0.]), .3)
        self.assertTrue(held)
        self.assertAlmostEqual(c, .144)
        np.testing.assert_allclose(g, [.2, 0.], atol=1e-9)    # same world point, we moved 10 cm

    def test_long_dropout_falls_back(self):
        h = MatchHold(.6)
        h.update(True, np.array([.3, 0.]), .144, np.zeros(3), 0.)
        g, c, held = h.update(False, np.array([.2, .1]), .12, np.zeros(3), 1.)
        self.assertFalse(held)
        self.assertAlmostEqual(c, .12)
