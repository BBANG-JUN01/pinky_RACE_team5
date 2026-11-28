import math
import unittest

from pinky_gp_navigation.lap_segments import make_segments, nearest_index, should_handoff, track_progress, next_segment


class LapSegmentTests(unittest.TestCase):
    def test_covers_full_lap_and_ends_at_start(self):
        segs = make_segments(177, 40, laps=1, segment_pts=50, overlap_pts=10)
        self.assertEqual(segs[0][0], 40)
        self.assertEqual(segs[-1][-1], 40 + 177)
        covered = set(k for s in segs for k in s)
        self.assertEqual(covered, set(range(40, 40 + 178)))

    def test_segments_overlap_and_never_return_to_own_start(self):
        segs = make_segments(177, 0, segment_pts=50, overlap_pts=10)
        for a, b in zip(segs, segs[1:]):
            self.assertEqual(b[0], a[-1] - 10)
        for s in segs:
            self.assertLess(len(s), 177)      # 한 구간 안에서 시작점=끝점 없음

    def test_no_tiny_tail(self):
        segs = make_segments(100, 0, segment_pts=45, overlap_pts=5)
        self.assertGreaterEqual(len(segs[-1]), 45 // 3)

    def test_two_laps(self):
        self.assertEqual(make_segments(60, 5, laps=2, segment_pts=20, overlap_pts=4)[-1][-1], 125)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            make_segments(100, 0, segment_pts=10, overlap_pts=10)

    def test_nearest_and_handoff(self):
        pts = [(0, 0), (1, 0), (2, 0)]
        self.assertEqual(nearest_index(pts, (1.1, .1))[0], 1)
        self.assertTrue(should_handoff(.5, .6, True))
        self.assertFalse(should_handoff(.5, .6, False))
        self.assertFalse(should_handoff(float('nan'), .6, True))

    def test_track_progress_window_and_monotonic(self):
        # U자 경로: 0..9 위쪽, 10..19 아래쪽 (0.3 m 떨어진 인접 구간)
        pts = [(i * .1, .3) for i in range(10)] + [((19 - i) * .1, 0.) for i in range(10, 20)]
        idx, _ = track_progress(pts, (0.5, 0.05), 3)        # 아래쪽에 더 가깝지만 창 밖
        self.assertLess(idx, 10)
        self.assertEqual(track_progress(pts, (0., .3), 6)[0], 6)   # 뒤로 가지 않음

    def test_next_segment(self):
        self.assertEqual(next_segment(40, 177, 50)[0], 38)
        self.assertEqual(next_segment(150, 177, 50)[-1], 177)
        self.assertEqual(next_segment(120, 177, 50)[-1], 177)     # 짧은 꼬리 합침


if __name__ == '__main__':
    unittest.main()
