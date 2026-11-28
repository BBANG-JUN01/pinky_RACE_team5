"""race_bridge (runs on the Pi): vision + race_manager results -> race/limit.

Subscribes (relative names, so a namespace/domain applies):
  vision/start_light, vision/flag   (PC vision, JSON String)
  race/lead_policy                                      (PC lead_policy.py, JSON String)
  race/state                                            (PC race_manager, JSON String)
  loop/status, loop/lap_state, loop/lap                 (this robot's racer: overtake room,
                                                         distance since the gate, gate crossings)
Publishes:
  race/limit  JSON {cap, reason, reasons, overtake, go, red, stamp} at 10 Hz.

The racer (node.py, race_limit_required:=true from run.py --race) uses min(cap).
Pure Python + std_msgs only: no OpenCV/YOLO on the Pi.
"""
import json
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import String, Empty
from .race_rules import RaceRules, RaceConfig
from .ros_support import latch

INPUTS = {'start_light': 'vision/start_light', 'flag': 'vision/flag',
          'lead_policy': 'race/lead_policy', 'race_state': 'race/state',
          'racer_status': 'loop/status', 'lap_state': 'loop/lap_state', 'lap': 'loop/lap'}
LATCHED = ('race_state', 'lap_state', 'lap')


class RaceBridge(Node):
    def __init__(self):
        super().__init__('race_bridge')
        cfg = RaceConfig(**{k: self.declare_parameter(k, v).value for k, v in vars(RaceConfig()).items()})
        self.max_speed = float(self.declare_parameter('max_speed', .25).value)     # DRS ceiling
        self.base_speed = float(self.declare_parameter('base_speed', .15).value)   # normal top speed
        self.rules = RaceRules(cfg)
        self.pub = self.create_publisher(String, 'race/limit', 1)
        self.last_reason = None
        self.started = self.get_clock().now().nanoseconds * 1e-9
        for name, topic in INPUTS.items():
            qos = latch() if name in LATCHED else 10
            self.create_subscription(String, topic, lambda m, n=name: self.receive(n, m), qos)
        self.create_subscription(Empty, 'race/bridge_reset', lambda _m: self.rules.reset(self.rules.race_id), 1)
        self.create_timer(.1, self.tick)

    def receive(self, name, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn(f'{name}: JSON 아님, 무시', throttle_duration_sec=2.)
            return
        if name == 'lap':
            # loop/lap is latched: an event from before this bridge started is old news.
            try:
                if float(payload.get('stamp', 0.)) < self.started - 1.:
                    return
            except (TypeError, ValueError, AttributeError):
                return
        self.rules.feed(name, payload, time.monotonic())

    def tick(self):
        out = self.rules.evaluate(time.monotonic(), self.max_speed, self.base_speed)
        out['stamp'] = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(String(data=json.dumps(out)))
        if out['reason'] != self.last_reason:
            self.get_logger().info(f"race limit {out['cap']:.2f} m/s ({', '.join(out['reasons']) or 'NORMAL'})")
            self.last_reason = out['reason']


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = RaceBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
