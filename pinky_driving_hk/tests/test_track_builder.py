import math
import unittest

import numpy as np

from pinky_gp_navigation import track_builder as tb


def ring_grid(res=0.02, r_in=0.6, r_out=1.0, size=2.6):
    n = int(size / res)
    c = (np.arange(n) + 0.5) * res - size / 2
    X, Y = np.meshgrid(c, c)
    R = np.hypot(X, Y)
    img = np.full((n, n), tb.UNKNOWN, np.uint8)
    img[(R > r_in) & (R < r_out)] = tb.FREE
    img[((R >= r_out) & (R < r_out + 0.04)) | ((R <= r_in) & (R > r_in - 0.04))] = tb.OCC
    return img, (-size / 2, -size / 2)


class TrackBuilderTests(unittest.TestCase):
    def test_icp_recovers_small_transform(self):
        rng = np.random.default_rng(0)
        t = np.linspace(0, 2 * np.pi, 400)
        dst = np.c_[np.cos(t) * 1.0, np.sin(2 * t) * 0.5] + rng.normal(0, .003, (400, 2))
        th, dx, dy = math.radians(3), .04, -.03
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        src = (dst - [dx, dy]) @ R  # src를 R,t로 옮기면 dst
        ex, ey, eth, rms, frac = tb.icp_2d(src, dst)
        self.assertAlmostEqual(eth, th, delta=math.radians(.3))
        self.assertAlmostEqual(ex, dx, delta=.01); self.assertAlmostEqual(ey, dy, delta=.01)

    def test_loop_correction_endpoints(self):
        poses = np.c_[np.linspace(0, 1, 11), np.zeros(11), np.zeros(11)]
        s = tb.path_length(poses[:, :2])
        out = tb.apply_loop_correction(poses, s, s[-1], (0.1, 0.2, 0.05))
        np.testing.assert_allclose(out[0], poses[0])
        self.assertAlmostEqual(out[-1, 2], 0.05)

    def test_center_path_moves_offset_traj_to_ring_center(self):
        img, origin = ring_grid()
        t = np.linspace(0, 2 * np.pi, 200, endpoint=False)
        traj = np.c_[0.68 * np.cos(t), 0.68 * np.sin(t)]          # 안쪽 벽에 치우친 궤적
        path = tb.center_path(img, origin, 0.02, traj)
        r = np.hypot(path[:, 0], path[:, 1])
        self.assertLess(abs(r.mean() - 0.8), 0.03)
        self.assertLess(r.std(), 0.02)

    def test_clearance_check(self):
        img, origin = ring_grid()
        clear = tb.clearance_map(img, 0.02)
        t = np.linspace(0, 2 * np.pi, 120, endpoint=False)
        ok, cmin, _, bad = tb.check_clearance(np.c_[.8 * np.cos(t), .8 * np.sin(t)], clear, origin, .02, .15)
        self.assertTrue(ok); self.assertGreater(cmin, .17)
        ok, cmin, _, bad = tb.check_clearance(np.c_[.65 * np.cos(t), .65 * np.sin(t)], clear, origin, .02, .15)
        self.assertFalse(ok); self.assertGreater(bad, .9)

    def test_push_from_walls_fixes_low_clearance(self):
        img, origin = ring_grid()
        clear = tb.clearance_map(img, 0.02)
        t = np.linspace(0, 2 * np.pi, 120, endpoint=False)
        r = .8 - .12 * np.exp(-((t - np.pi) / .3) ** 2)      # 한 곳만 안쪽 벽으로 쏠림
        xy = tb.push_from_walls(np.c_[r * np.cos(t), r * np.sin(t)], clear, origin, .02, .16)
        ok, cmin, _, _ = tb.check_clearance(xy, clear, origin, .02, .15)
        self.assertTrue(ok, cmin)

    def test_find_loop_closure(self):
        t = np.linspace(0, 2.2 * np.pi, 500)
        k, s_close, gap = tb.find_loop_closure(np.c_[np.cos(t), np.sin(t)])
        self.assertLess(gap, .02); self.assertAlmostEqual(s_close, 2 * np.pi, delta=.05)

    def test_curvature_of_circle(self):
        t = np.linspace(0, 2 * np.pi, 400, endpoint=False)
        _, k = tb.headings_and_curvature(np.c_[.5 * np.cos(t), .5 * np.sin(t)])
        self.assertAlmostEqual(float(np.median(k)), 2.0, delta=.02)


    def test_first_lap_closure_in_multi_lap(self):
        t = np.linspace(0, 2 * np.pi * 2.6, 2000)            # 2.6 바퀴, 반지름 1 m
        xy = np.c_[np.cos(t), np.sin(t)]
        k, s_close, gap = tb.find_loop_closure(xy, first_within=0.3)
        self.assertAlmostEqual(s_close, 2 * np.pi, delta=0.05)
        k2, s2, _ = tb.find_loop_closure(xy)                  # 기존 방식은 뒤쪽 바퀴
        self.assertGreater(s2, 2 * np.pi * 1.5)

if __name__ == '__main__':
    unittest.main()
