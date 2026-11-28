"""D/S01. 로봇에서 실행하는 최종 명령 guard 노드.

이 노드만 base 모터 토픽(output_topic, 기본 /cmd_vel)에 publish한다.
- 입력: 출처별 후보 Twist (nav/recon/grid), 센서(scan, odom), PC heartbeat, E-stop
- 출력: 고정 주기 Twist (정지 중에는 0을 계속 발행), StopState
- 서비스: enable(SetBool), release_estop(Trigger)

pinky_bringup에는 cmd_vel timeout이 없다(마지막 명령 유지). 그래서 이 노드는
정지 중에도 0을 계속 발행하고, 종료 시 0을 여러 번 보낸다. 노드가 비정상 종료하면
base는 마지막 값을 유지하므로 base 쪽 watchdog은 별도 과제로 남는다.
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header
from std_srvs.srv import SetBool, Trigger
from pinky_gp_interfaces.msg import StopState

from .command_guard import CommandGuard
from .guard_core import GuardCore
from .robot_health import HealthMonitor


class GuardNode(Node):
    def __init__(self):
        super().__init__('gp_guard')
        p = self.declare_parameter
        self.robot_id = p('robot_id', 'robot_a').value
        output_topic = p('output_topic', '/cmd_vel').value
        rate_hz = float(p('rate_hz', 30.0).value)
        phase = p('phase', 'RACING').value
        max_linear = float(p('max_linear', 0.10).value)
        max_angular = float(p('max_angular', 0.8).value)
        cmd_timeout = float(p('command_timeout', 0.25).value)
        deadlines = {
            'scan': float(p('scan_timeout', 0.5).value),
            'odom': float(p('odom_timeout', 0.3).value),
        }
        hb_timeout = float(p('heartbeat_timeout', 0.5).value)
        if hb_timeout > 0:
            deadlines['heartbeat'] = hb_timeout
        ns = f'/{self.robot_id}/gp'
        inputs = {
            'nav': p('nav_topic', f'{ns}/cmd_vel/nav').value,
            'recon': p('recon_topic', f'{ns}/cmd_vel/recon').value,
            'grid': p('grid_topic', f'{ns}/cmd_vel/grid').value,
        }

        self.core = GuardCore(CommandGuard(max_linear, max_angular, cmd_timeout),
                              HealthMonitor(deadlines), phase=phase)
        self.pub = self.create_publisher(Twist, output_topic, 10)
        self.stop_pub = self.create_publisher(StopState, f'{ns}/stop_state', 10)
        for source, topic in inputs.items():
            self.create_subscription(
                Twist, topic, lambda m, s=source: self.core.on_command(
                    s, m.linear.x, m.angular.z, time.monotonic()), 10)
        self.create_subscription(LaserScan, p('scan_topic', '/scan').value,
                                 lambda _: self.core.on_input('scan', time.monotonic()),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic', '/odom').value,
                                 lambda _: self.core.on_input('odom', time.monotonic()), 10)
        if 'heartbeat' in deadlines:
            self.create_subscription(Header, f'{ns}/heartbeat',
                                     lambda _: self.core.on_input('heartbeat', time.monotonic()), 10)
        self.create_subscription(Bool, f'{ns}/estop', self._on_estop, 10)
        self.create_service(SetBool, f'{ns}/enable', self._on_enable)
        self.create_service(Trigger, f'{ns}/release_estop', self._on_release)
        self.last_reason = None
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f'guard up: out={output_topic} phase={phase} max=({max_linear} m/s, {max_angular} rad/s) '
            f'cmd_timeout={cmd_timeout}s deadlines={deadlines} inputs={inputs} (DISABLED)')

    def _on_estop(self, msg):
        was = self.core.estop_latched
        self.core.on_estop(msg.data)
        if msg.data and not was:
            self._publish_zero()
            self.get_logger().warn('E-STOP latched')

    def _on_enable(self, req, res):
        res.success, res.message = self.core.set_enabled(req.data, time.monotonic())
        self.get_logger().info(f'enable({req.data}) -> {res.success} {res.message}')
        return res

    def _on_release(self, _req, res):
        res.success, res.message = self.core.release_estop()
        self.get_logger().info(f'release_estop -> {res.success} {res.message}')
        return res

    def _tick(self):
        now = time.monotonic()
        out = self.core.tick(now)
        msg = Twist()
        msg.linear.x, msg.angular.z = out.linear, out.angular
        self.pub.publish(msg)
        state = StopState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.robot_id = self.robot_id
        state.active_reasons = list(out.active_reasons)
        state.latched_estop = out.latched_estop
        self.stop_pub.publish(state)
        key = (out.reason, out.active_reasons)
        if key != self.last_reason:
            self.get_logger().info(f'output reason={out.reason} active={list(out.active_reasons)}')
            self.last_reason = key

    def _publish_zero(self, repeat=1):
        for _ in range(repeat):
            self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = GuardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node._publish_zero(repeat=5)
            time.sleep(0.05)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
