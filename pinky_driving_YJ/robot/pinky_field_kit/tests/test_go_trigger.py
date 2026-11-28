import os, sys, tempfile, time, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'lib'))
from lock_rules import GoTrigger


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(); self.p = os.path.join(self.d, 'GO')

    def touch(self, age=0.0):
        open(self.p, 'w').close(); t = time.time() - age; os.utime(self.p, (t, t))

    def test_no_file(self):
        g = GoTrigger(self.p); self.assertIsNone(g.take(time.time())); self.assertIsNone(g.step(time.time(), False, True))

    def test_fresh_file_arms_and_is_removed(self):
        g = GoTrigger(self.p); self.touch(); now = time.time()
        self.assertEqual(g.take(now), 'TAKEN'); self.assertFalse(os.path.exists(self.p))
        self.assertEqual(g.step(now, False, True), 'ARM'); self.assertIsNone(g.step(now, False, True))

    def test_stale_file_ignored(self):
        g = GoTrigger(self.p); self.touch(age=5.0); now = time.time()
        self.assertEqual(g.take(now), 'STALE'); self.assertFalse(os.path.exists(self.p))
        self.assertIsNone(g.step(now, False, True))

    def test_already_running(self):
        g = GoTrigger(self.p); self.touch(); now = time.time(); g.take(now)
        self.assertEqual(g.step(now, True, True), 'ALREADY')

    def test_waits_for_service_then_arms(self):
        g = GoTrigger(self.p, wait_s=3.0); self.touch(); now = time.time(); g.take(now)
        self.assertIsNone(g.step(now + 1.0, False, False))
        self.assertEqual(g.step(now + 1.5, False, True), 'ARM')

    def test_gives_up_without_service(self):
        g = GoTrigger(self.p, wait_s=3.0); self.touch(); now = time.time(); g.take(now)
        self.assertEqual(g.step(now + 3.1, False, False), 'NO_SERVICE')


if __name__ == '__main__':
    unittest.main()
