import json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'lib'))
from lock_rules import ArmLockRules


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(); self.a = os.path.join(self.d, 'arm'); self.s = os.path.join(self.d, 'stop')
        self.r = ArmLockRules(self.a, self.s)

    def tok(self, p, t):
        with open(p, 'w') as f: json.dump({'t': t}, f)

    def test_stray_arm_without_token_rejected(self):
        self.assertEqual(self.r.on_armed(False, 100), 'SAME')      # 시작 때 latched False
        self.assertEqual(self.r.on_armed(True, 100), 'REJECT')
        self.assertEqual(self.r.on_armed(False, 100.1), 'SAME')    # 되돌린 결과

    def test_go_token_accepted_once(self):
        self.tok(self.a, 100); self.assertEqual(self.r.on_armed(True, 100.2), 'ARMED')
        self.assertEqual(self.r.on_armed(True, 101), 'SAME')
        self.assertEqual(self.r.on_armed(False, 130), 'STOPPED_OTHER')   # 안전장치/결승
        self.assertEqual(self.r.on_armed(True, 104), 'REJECT')           # 같은 토큰 재사용 금지

    def test_old_token_rejected(self):
        self.tok(self.a, 100); self.assertEqual(self.r.on_armed(True, 111), 'REJECT')

    def test_stop_token(self):
        self.tok(self.a, 100); self.r.on_armed(True, 100)
        self.tok(self.s, 150); self.assertEqual(self.r.on_armed(False, 150.1), 'STOPPED')

    def test_broken_token(self):
        open(self.a, 'w').write('garbage'); self.assertEqual(self.r.on_armed(True, 1), 'REJECT')


if __name__ == '__main__':
    unittest.main()
