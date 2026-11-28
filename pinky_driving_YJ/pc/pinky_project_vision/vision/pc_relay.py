"""PC-side relay: receive the robot camera and scan ONCE over Wi-Fi and republish them
under pc/... for the PC vision nodes (each extra subscriber on the robot topic made the
robot send another copy over Wi-Fi, which stalled its scan). Robot nodes never subscribe
to pc/..., so the republished copies stay on this PC."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, LaserScan
from tf2_msgs.msg import TFMessage


class PcRelay(Node):
    def __init__(self):
        super().__init__('pc_relay')
        self.img_pub = self.create_publisher(CompressedImage, 'pc/camera/image_raw/compressed', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, 'pc/scan', qos_profile_sensor_data)
        self.n = {'img': 0, 'scan': 0}
        self.create_subscription(CompressedImage, 'camera/image_raw/compressed', self.on_img, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        tf_qos = QoSProfile(depth=100)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.tf_pub = self.create_publisher(TFMessage, 'pc/tf', tf_qos)
        self.tfs_pub = self.create_publisher(TFMessage, 'pc/tf_static', static_qos)
        # BEST_EFFORT from the robot: a RELIABLE reader over slow Wi-Fi made the robot's
        # bringup block while publishing /tf, and its /odom stalled (guard ODOM_TIMEOUT).
        self.create_subscription(TFMessage, '/tf', self.tf_pub.publish,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TFMessage, '/tf_static', self.tfs_pub.publish, static_qos)
        self.create_timer(5.0, self.report)
        self.get_logger().info('relay camera/image_raw/compressed -> pc/..., scan -> pc/scan')

    def on_img(self, m):
        self.n['img'] += 1
        self.img_pub.publish(m)

    def on_scan(self, m):
        self.n['scan'] += 1
        self.scan_pub.publish(m)

    def report(self):
        self.get_logger().info(f"received img {self.n['img'] / 5:.1f} Hz, scan {self.n['scan'] / 5:.1f} Hz")
        self.n = {'img': 0, 'scan': 0}


def main():
    rclpy.init()
    rclpy.spin(PcRelay())


if __name__ == '__main__':
    main()
