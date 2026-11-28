import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'display'))
from display_map import build_inputs, green_notice, reset_for_new_racer, led_color, IDENTITY, GREEN
from pinky_gp_display.display_policy import select

def st(**kw):
    s = dict(status=None, status_t=0, armed=False, ever_armed=False, limit=None, limit_t=0, lap_t0=None, scan_ok=True, speed=0.)
    s.update(kw); return s

class T(unittest.TestCase):
    def sel(self, s, now=1.0): return select(build_inputs(s, now, 'B'))
    def test_idle(self): self.assertEqual(self.sel(st()).title, 'IDLE')
    def test_grid_ready(self):
        self.assertEqual(self.sel(st(status={'reason': 'DISARMED'})).state, 'GRID_READY')
    def test_racing_and_lap(self):
        s = st(status={'reason': 'DRIVING', 'target_speed': .14}, armed=True, ever_armed=True, lap_t0=0., status_t=4.9, limit_t=4.9,
               limit={'laps': 2, 'lap_times': [61.0, 60.0], 'reasons': []})
        scr = self.sel(s, 5.0); self.assertEqual(scr.state, 'RACING'); self.assertEqual(scr.lap, 3)
    def test_yellow(self):
        s = st(status={'reason': 'DRIVING'}, armed=True, ever_armed=True, limit={'reasons': ['YELLOW'], 'laps': 0})
        self.assertEqual(self.sel(s).state, 'YELLOW')
    def test_red(self):
        s = st(status={'reason': 'RACE_HOLD'}, armed=True, ever_armed=True, limit={'reasons': ['RED'], 'red': True})
        self.assertEqual(self.sel(s).state, 'RED')
    def test_drs_led(self):
        s = {'reason': 'DRIVING', 'target_speed': .24}
        self.assertEqual(led_color('B', s, None, True), GREEN)
        self.assertEqual(led_color('B', {'reason': 'DRIVING', 'target_speed': .15}, None, True), IDENTITY['B'])
        self.assertEqual(led_color('B', s, None, False), IDENTITY['B'])
        self.assertEqual(self.sel(st(status=s, armed=True, ever_armed=True)).state, 'DRS_ON')
    def test_finished(self):
        s = st(status={'reason': 'FINISHED_STOP'}, armed=False, ever_armed=True)
        self.assertEqual(self.sel(s).state, 'FINISHED')
    def test_stopped_by_safety(self):
        s = st(status={'reason': 'ODOM_TIMEOUT'}, armed=False, ever_armed=True)
        self.assertEqual(self.sel(s).state, 'FAULT')
    def test_stale(self):
        s = st(status={'reason': 'DRIVING'}, status_t=0, armed=True, ever_armed=True)
        self.assertEqual(self.sel(s, 5.0).state, 'FAULT')
    def test_checkered_is_not_red(self):
        s = st(status={'reason': 'DRIVE', 'target_speed': .14}, armed=True, ever_armed=True,
               limit={'reasons': ['CHECKERED'], 'red': False, 'checkered': True, 'laps': 3})
        self.assertNotEqual(self.sel(s).state, 'RED')
    def test_red_flag_word(self):
        s = st(status={'reason': 'RACE_HOLD'}, armed=True, ever_armed=True, limit={'reasons': ['RED_FLAG']})
        self.assertEqual(self.sel(s).state, 'RED')
    def test_stale_red_before_start_shows_grid_ready(self):
        s = st(status={'reason': 'DISARMED'}, limit={'reasons': ['RED_FLAG'], 'red': True})
        self.assertEqual(self.sel(s).state, 'GRID_READY')
    def test_planner_hold_is_blocked(self):
        s = st(status={'reason': 'NO_OBSERVED_SAFE_PATH'}, armed=True, ever_armed=True, limit={'reasons': []})
        scr = self.sel(s); self.assertEqual((scr.state, scr.primary_reason), ('STOP', 'BLOCKED'))
    def test_green_notice(self):
        s = st(status={'reason': 'DRIVE', 'target_speed': .14}, armed=True, ever_armed=True, limit={'reasons': []})
        self.assertEqual(green_notice(self.sel(s), 1.0, 2.0).title, 'GREEN')
        self.assertNotEqual(green_notice(self.sel(s), 3.0, 2.0).title, 'GREEN')
    def test_new_racer_resets_to_grid_ready(self):
        s = st(status={'reason': 'DISARMED'}, status_t=0.9, armed=False, ever_armed=True, lap_t0=0.,
               limit={'reasons': ['RED_FLAG'], 'red': True, 'laps': 2, 'lap_times': [60., 59.]}, limit_t=0.9)
        self.assertIn(self.sel(s).state, ('STOP', 'RED'))   # 지난 경기 화면
        n = reset_for_new_racer(s)
        self.assertEqual(self.sel(n).state, 'GRID_READY')
        self.assertTrue(s['ever_armed'])          # 원래 dict 는 그대로
    def test_render_all(self):
        from pinky_gp_display.lcd_render import Fonts, render
        f = Fonts('')
        for s in (st(), st(status={'reason': 'DISARMED'}),
                  st(status={'reason': 'DRIVING', 'target_speed': .24}, armed=True, ever_armed=True, lap_t0=0.)):
            img = render(self.sel(s), f); self.assertEqual(img.size, (320, 240))

if __name__ == '__main__': unittest.main()
