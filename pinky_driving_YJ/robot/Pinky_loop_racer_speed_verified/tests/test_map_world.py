"""The user's SLAM map loads as a closed drivable loop that the robot fits through."""
import unittest
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; MAP = ROOT / 'maps' / 'map.yaml'
try:
    import cv2; HAVE = MAP.exists()
except ImportError: HAVE = False

@unittest.skipUnless(HAVE, 'map or OpenCV missing')
class MapWorldTest(unittest.TestCase):
    def test_loop_and_width(self):
        import sys; sys.path.insert(0, str(ROOT / 'validation'))
        from map_world import MapWorld
        from pinky_loop_racer.config import Config
        w = MapWorld(str(MAP), (0., 0.)); cfg = Config()
        self.assertGreater(w.grid.sum() * w.resolution ** 2, 2.)
        self.assertFalse(w.collision(np.array([0., 0., 0.]), cfg))
        self.assertTrue(w.free(np.array([[.40, .145], [.40, -.14]])).all())     # assumed marker spots are on the floor

    def test_pretrained_reference_loads(self):
        import json, tempfile, shutil
        from pinky_loop_racer.config import Config
        from pinky_loop_racer.experience import LineExperience
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / 'integrated').mkdir(); shutil.copy(ROOT / 'pretrained' / 'reference.json', Path(d) / 'integrated' / 'reference.json')
            e = LineExperience(Config(memory_dir=d, lap_source='marker', line_learning=True, max_speed=.20))
            self.assertIsNotNone(e.data); self.assertEqual(e.data['seconds'], 999.)
            self.assertLessEqual(max(e.active_caps), .20); e.close()

if __name__ == '__main__': unittest.main()
