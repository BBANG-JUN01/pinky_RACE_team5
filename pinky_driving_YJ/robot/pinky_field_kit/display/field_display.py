#!/usr/bin/env python3
"""몸통 LED + 전면 LCD (로봇에서 실행, go.sh 가 레이서와 같이 띄움).

- 로봇 안 토픽만 읽음 (loop/status, loop/armed, race/limit, scan). Wi-Fi로 아무것도 안 보냄.
- LED: 평소 팀 구분색 (B #01DCE3), DRS가 실제로 켜진 동안만 초록. LED 서버(/set_led) 필요.
- LCD: 팀원 화면 코드(pinky_gp_display, 수정 없음)로 대기 → 주행(랩·랩타임) → 노랑/빨강/체커 → DRS → 정지 → 결승.

  python3 field_display.py --ros-args -p label:=B [-p lcd_backend:=file] [-p led:=false]
"""
import json, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from display_map import build_inputs, flags, fresh_state, green_notice, led_color, reset_for_new_racer  # noqa: E402
READY = os.path.join(os.environ.get('PINKY_FIELD_RUN') or os.path.expanduser('~/.pinky_field'), 'ready')
from pinky_gp_display.display_policy import select  # noqa: E402


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import Bool, String
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    class FieldDisplay(Node):
        def __init__(self):
            super().__init__('pinky_field_display')
            P = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
            self.label = str(P('label', 'B'))
            self.use_led = bool(P('led', True))
            lcd_kind = str(P('lcd_backend', 'pinky'))
            best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.s = fresh_state(); self.ready_seen = self.read_ready()
            self.create_subscription(String, 'loop/status', self.status_cb, 1)
            self.create_subscription(String, 'race/limit', self.limit_cb, 1)
            self.create_subscription(Bool, 'loop/armed', self.armed_cb, latch)
            self.create_subscription(LaserScan, 'scan', lambda m: self.s.__setitem__('scan_t', time.monotonic()), best)
            self.create_subscription(Odometry, 'odom', self.odom_cb, best)
            self.led_cli = None; self.sent = None; self.busy = False; self.fail_t = 0.0
            if self.use_led:
                try:
                    from pinky_interfaces.srv import SetLed
                    self.SetLed = SetLed
                    self.led_cli = self.create_client(SetLed, '/set_led')
                except ImportError as exc:
                    self.get_logger().warn(f'LED 끔 (pinky_interfaces 없음: {exc})')
            self.lcd = None
            if lcd_kind != 'none':
                try:
                    from pinky_gp_display.lcd_output import LcdWorker, make_backend
                    from pinky_gp_display.lcd_render import Fonts
                    self.lcd = LcdWorker(lambda: make_backend(lcd_kind, '/tmp/pinky_field_lcd.png'), Fonts(''),
                                         rotate=int(P('lcd_rotate', 0)),
                                         log=lambda lv, msg: self.get_logger().warn(msg, throttle_duration_sec=5.))
                except Exception as exc:
                    self.get_logger().warn(f'LCD 끔: {exc!r}')
            self.last_state = None; self.lcd_t = 0.0
            self.flag_seen = 'NORMAL'; self.green_until = 0.0
            self.create_timer(0.1, self.tick)
            self.get_logger().info(f'field_display {self.label}: LED {"on" if self.led_cli else "off"}, LCD {lcd_kind}')

        def status_cb(self, m):
            try:
                self.s['status'] = json.loads(m.data); self.s['status_t'] = time.monotonic()
            except ValueError:
                pass

        def limit_cb(self, m):
            try:
                lim = json.loads(m.data)
            except ValueError:
                return
            self.s['limit'] = lim; self.s['limit_t'] = time.monotonic()
            laps = int(lim.get('laps') or 0)
            if laps > self.s['laps_seen']:
                self.s['laps_seen'] = laps; self.s['lap_t0'] = time.monotonic()

        def armed_cb(self, m):
            if m.data and not self.s['armed'] and not self.s['ever_armed']:
                self.s['lap_t0'] = time.monotonic()
            self.s['armed'] = bool(m.data)
            if m.data:
                self.s['ever_armed'] = True

        def odom_cb(self, m):
            self.s['speed'] = float(m.twist.twist.linear.x)

        @staticmethod
        def read_ready():
            try:
                with open(READY) as f:
                    return f.read().strip() or None
            except OSError:
                return None

        def tick(self):
            now = time.monotonic()
            ready = self.read_ready()
            if ready != self.ready_seen:
                self.ready_seen = ready
                if ready:   # 새 레이서가 정지 상태로 준비됨 → 처음처럼 GRID READY
                    self.s = reset_for_new_racer(self.s); self.flag_seen = 'NORMAL'; self.green_until = 0.0
                    self.get_logger().info(f'새 레이서 준비 (pid {ready}): 표시 초기화')
            self.s['scan_ok'] = now - self.s['scan_t'] < 0.6 or self.s['status'] is None
            inp = build_inputs(self.s, now, self.label)
            fresh_lim = self.s['limit'] if now - self.s['limit_t'] < 2.0 else None
            red, yellow, _ = flags(fresh_lim)
            flag = 'RED' if red else 'YELLOW' if yellow else 'NORMAL'
            if self.flag_seen != 'NORMAL' and flag == 'NORMAL' and inp.phase in ('RACING', 'FINISHING'):
                self.green_until = now + 3.0
            elif flag != 'NORMAL':
                self.green_until = 0.0
            self.flag_seen = flag
            scr = green_notice(select(inp), now, self.green_until)
            if self.led_cli is not None:
                rgb = led_color(self.label, self.s['status'] if now - self.s['status_t'] < 1.5 else None,
                                self.s['limit'], self.s['armed'])
                if rgb != self.sent and not self.busy and now - self.fail_t > 1.0 and self.led_cli.service_is_ready():
                    req = self.SetLed.Request(); req.command = 'fill'; req.r, req.g, req.b = map(int, rgb)
                    self.busy = True
                    fut = self.led_cli.call_async(req)
                    fut.add_done_callback(lambda f, rgb=rgb: self._done(f, rgb))
            if self.lcd is not None and (scr.state != self.last_state or now - self.lcd_t > 0.25):
                self.lcd.submit(scr); self.lcd_t = now
            if scr.state != self.last_state:
                self.get_logger().info(f'display {scr.state} ({scr.primary_reason})')
                self.last_state = scr.state

        def _done(self, f, rgb):
            self.busy = False
            try:
                r = f.result()
            except Exception:
                r = None
            if r is not None and getattr(r, 'success', True):
                self.sent = rgb
            else:
                self.fail_t = time.monotonic()

    rclpy.init()
    n = FieldDisplay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.lcd is not None:
            n.lcd.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
