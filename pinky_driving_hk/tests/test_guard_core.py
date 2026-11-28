import unittest
from pinky_gp_guard.command_guard import CommandGuard
from pinky_gp_guard.robot_health import HealthMonitor
from pinky_gp_guard.guard_core import GuardCore


def make(heartbeat=True):
    deadlines = {'scan': .5, 'odom': .3}
    if heartbeat:
        deadlines['heartbeat'] = .5
    return GuardCore(CommandGuard(.1, .8, .25), HealthMonitor(deadlines))


def feed(core, now, names=('scan', 'odom', 'heartbeat')):
    for n in names:
        core.on_input(n, now)


class GuardCoreTests(unittest.TestCase):
    def test_starts_disabled_and_outputs_zero(self):
        c = make(); feed(c, 1.); c.on_command('nav', .1, 0., 1.)
        out = c.tick(1.01)
        self.assertEqual((out.linear, out.angular), (0., 0.))
        self.assertIn('DISABLED:STARTUP', out.active_reasons)

    def test_enable_refused_with_faults(self):
        c = make(); c.on_input('scan', 1.)
        ok, why = c.set_enabled(True, 1.01)
        self.assertFalse(ok); self.assertIn('odom', why)

    def test_enabled_passes_and_limits(self):
        c = make(); feed(c, 1.); self.assertTrue(c.set_enabled(True, 1.)[0])
        c.on_command('nav', .3, .3, 1.05)
        out = c.tick(1.1)
        self.assertAlmostEqual(out.linear, .1); self.assertAlmostEqual(out.angular, .1)
        self.assertEqual(out.reason, 'OK')

    def test_enable_clears_old_commands(self):
        c = make(); feed(c, 1.); c.on_command('nav', .1, 0., 1.)
        c.set_enabled(True, 1.01)
        self.assertEqual(c.tick(1.02).reason, 'NO_CONTROL_AUTHORITY')

    def test_command_timeout_stops(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.); c.on_command('nav', .1, 0., 1.)
        feed(c, 1.2)
        out = c.tick(1.3)
        self.assertEqual((out.linear, out.reason), (0., 'COMMAND_TIMEOUT'))
        self.assertTrue(c.enabled)   # 명령 끊김은 정지만, enable 유지

    def test_sensor_timeout_disables_and_needs_reenable(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.)
        out = c.tick(1.4)            # odom 0.3s 초과
        self.assertEqual(out.linear, 0.); self.assertFalse(c.enabled)
        self.assertIn('TIMEOUT:odom', out.active_reasons)
        feed(c, 1.5); c.on_command('nav', .1, 0., 1.5)
        self.assertEqual(c.tick(1.51).linear, 0.)   # 복구돼도 자동 재출발 없음
        self.assertTrue(c.set_enabled(True, 1.51)[0])
        c.on_command('nav', .1, 0., 1.52)
        self.assertAlmostEqual(c.tick(1.53).linear, .1)

    def test_heartbeat_loss_stops(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.)
        feed(c, 1.4, ('scan', 'odom')); c.on_command('nav', .1, 0., 1.55)
        out = c.tick(1.6)
        self.assertEqual(out.linear, 0.); self.assertIn('TIMEOUT:heartbeat', out.active_reasons)

    def test_estop_latch_release_sequence(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.)
        c.on_estop(True)
        self.assertFalse(c.enabled)
        self.assertEqual(c.release_estop()[0], False)          # 입력이 아직 True
        c.on_estop(False)
        self.assertTrue(c.estop_latched)                        # 입력 해제만으로는 안 풀림
        self.assertEqual(c.set_enabled(True, 1.01), (False, 'ESTOP_LATCHED'))
        self.assertTrue(c.release_estop()[0])
        out = c.tick(1.02)
        self.assertEqual(out.linear, 0.); self.assertFalse(c.enabled)   # release != enable
        self.assertTrue(c.set_enabled(True, 1.02)[0])

    def test_multiple_reasons_all_reported(self):
        c = make(); c.on_estop(True)
        out = c.tick(1.)
        self.assertIn('ESTOP', out.active_reasons)
        self.assertTrue(any(r.startswith('DISABLED') for r in out.active_reasons))
        self.assertIn('TIMEOUT:scan', out.active_reasons)

    def test_reverse_and_other_sources_rejected(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.)
        c.on_command('recon', .1, 0., 1.01)
        self.assertEqual(c.tick(1.02).reason, 'NO_CONTROL_AUTHORITY')
        c.on_command('nav', -.1, 0., 1.03)
        self.assertEqual(c.tick(1.04).reason, 'REVERSE_NOT_ALLOWED')

    def test_nan_command_rejected(self):
        c = make(); feed(c, 1.); c.set_enabled(True, 1.)
        c.on_command('nav', float('nan'), 0., 1.01)
        self.assertEqual(c.tick(1.02).linear, 0.)

    def test_repeated_timestamp_ignored(self):
        c = make(); c.on_input('scan', 1.); c.on_input('scan', 1.)


if __name__ == '__main__':
    unittest.main()
