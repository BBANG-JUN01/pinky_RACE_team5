"""race_solo (runs on the Pi): solo race against another team's robot -> race/limit.

Replaces race_bridge + race_manager when only OUR robot is controlled.
Subscribes (relative names):
  vision/start_light, vision/flag   (PC vision for OUR camera, JSON)
  loop/lap                                              (our racer's gate crossings)
  race/solo_reset (std_msgs/Empty)                      new race: laps 0, GO/RED cleared
Publishes:
  race/limit  JSON {cap, reason, reasons, overtake, drs, go, red, laps, ...} at 10 Hz
The opponent itself is handled inside the planner (node.py, cfg.solo) from the lidar.
Pure Python + std_msgs: nothing heavy on the Pi.
"""
import json
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import String, Empty
from .solo_rules import SoloRules, SoloConfig
from .ros_support import latch

INPUTS = {'start_light': 'vision/start_light', 'flag': 'vision/flag'}   # no person detection (user 11-27)


class RaceSolo(Node):
    def __init__(self):
        super().__init__('race_solo')
        cfg = SoloConfig(**{k: self.declare_parameter(k, v).value for k, v in vars(SoloConfig()).items()})
        self.max_speed = float(self.declare_parameter('max_speed', .25).value)
        self.base_speed = float(self.declare_parameter('base_speed', .15).value)
        self.rules = SoloRules(cfg)
        self.pub = self.create_publisher(String, 'race/limit', 1)
        self.last_reason = None
        self.last_laps = 0
        for name, topic in INPUTS.items():
            self.create_subscription(String, topic, lambda m, n=name: self.receive(n, m), 10)
        # loop/lap is latched by the racer: an old event can arrive at start-up; it is
        # ignored because no GO has been seen yet.
        self.create_subscription(String, 'loop/lap', lambda m: self.receive('lap', m), latch())
        self.create_subscription(Empty, 'race/solo_reset', self.reset_cb, 1)
        self.create_timer(.1, self.tick)

    def reset_cb(self, _m):
        self.rules.reset()
        self.get_logger().info('new solo race: laps 0, waiting for start light')

    def receive(self, name, msg):
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warn(f'{name}: JSON 아님, 무시', throttle_duration_sec=2.)
            return
        try:
            self.rules.feed(name, payload, time.monotonic())
        except Exception as exc:          # a bad message must never kill the rule node
            self.get_logger().error(f'{name}: {exc!r}', throttle_duration_sec=2.)

    def tick(self):
        out = self.rules.evaluate(time.monotonic(), self.max_speed, self.base_speed)
        out['stamp'] = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(String(data=json.dumps(out)))
        if out['reason'] != self.last_reason:
            self.get_logger().info(f"race limit {out['cap']:.2f} m/s ({', '.join(out['reasons']) or out['reason']})")
            self.last_reason = out['reason']
        if out['laps'] != self.last_laps:
            self.get_logger().info(f"lap {out['laps']}/{out['race_laps']} times={out['lap_times']}")
            self.last_laps = out['laps']


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = RaceSolo()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
