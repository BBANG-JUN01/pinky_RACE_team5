#!/usr/bin/env python3
"""[로봇에서 실행] 핑키 프로 카메라(pinkylib.Camera) -> ROS 2 압축 영상 토픽.

제조사 pinkylib 의 Camera() / start() / get_frame() / close() 를 사용하고,
프레임을 JPEG 로 압축해 /camera/image_raw/compressed (sensor_msgs/CompressedImage) 로 발행한다.
와이파이로 노트북에 보내기 좋도록 원본 대신 압축 영상만 보낸다.

주의: 카메라는 한 번에 한 프로그램만 쓸 수 있다. Jupyter 에서 카메라를 쓰고 있으면 먼저 종료할 것.

실행 예 (로봇 터미널):
  python3 pinky_cam_pub.py
  python3 pinky_cam_pub.py --ros-args -p fps:=10.0 -p quality:=80 -p swap_rb:=true
  - swap_rb : 화면 색이 이상하면(빨강<->파랑 바뀜) true/false 를 바꿔 볼 것
  - 녹색 끼임 보정: 로그의 '지금 게인' 을 보고 고정 게인으로 지정
      python3 pinky_cam_pub.py --ros-args -p red_gain:=1.9 -p blue_gain:=1.6
    또는 자동 모드 바꾸기: -p awb_mode:=indoor (fluorescent / daylight / cloudy / tungsten)
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

try:
    import cv2
    HAVE_CV2 = True
except ImportError:            # OpenCV 가 없으면 Pillow 로 JPEG 압축
    HAVE_CV2 = False
    import io
    from PIL import Image as PILImage

from pinkylib import Camera


class PinkyCamPub(Node):
    def __init__(self):
        super().__init__('pinky_cam_pub')
        self.declare_parameter('topic', 'camera/image_raw/compressed')
        self.declare_parameter('frame_id', 'front_camera_link')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('quality', 85)
        self.declare_parameter('swap_rb', False)
        # 화이트밸런스 (녹색 끼임 보정). red_gain/blue_gain 이 0 이면 자동(AWB), 값을 주면 고정 게인
        self.declare_parameter('awb_mode', 'auto')     # auto / indoor / fluorescent / daylight / cloudy / tungsten
        self.declare_parameter('red_gain', 0.0)
        self.declare_parameter('blue_gain', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_id, self.quality, self.swap = g('frame_id'), int(g('quality')), bool(g('swap_rb'))
        self.pub = self.create_publisher(CompressedImage, g('topic'), qos_profile_sensor_data)   # Wi-Fi: 재전송 없이 최신 프레임
        self.cam = Camera()
        self.cam.start()
        self.gains = None
        self.set_white_balance(g('awb_mode'), float(g('red_gain')), float(g('blue_gain')))
        self.n, self.t0, self.shape = 0, time.monotonic(), None
        self.fail = 0
        self.create_timer(1.0 / float(g('fps')), self.tick)
        self.create_timer(3.0, self.report)
        self.get_logger().info(f"카메라 시작 -> {g('topic')} ({g('fps')} fps 목표, JPEG {self.quality}, "
                               f"{'OpenCV' if HAVE_CV2 else 'Pillow'} 압축)")

    def set_white_balance(self, mode, red, blue):
        """pinkylib.Camera 안의 Picamera2 에 화이트밸런스 설정 (제조사 코드는 그대로, 우리 쪽에서 설정만)."""
        picam2 = getattr(self.cam, 'picam2', None)
        if picam2 is None:
            self.get_logger().warn('picam2 를 찾을 수 없어 화이트밸런스 설정을 건너뜀')
            return
        try:
            if red > 0 and blue > 0:
                picam2.set_controls({'AwbEnable': False, 'ColourGains': (red, blue)})
                self.get_logger().info(f'화이트밸런스 고정: 빨강 {red:.2f}, 파랑 {blue:.2f}')
            else:
                from libcamera import controls
                modes = {'auto': 'Auto', 'indoor': 'Indoor', 'fluorescent': 'Fluorescent',
                         'daylight': 'Daylight', 'cloudy': 'Cloudy', 'tungsten': 'Tungsten'}
                m = getattr(controls.AwbModeEnum, modes.get(mode, 'Auto'))
                picam2.set_controls({'AwbEnable': True, 'AwbMode': m})
                self.get_logger().info(f'화이트밸런스 자동 ({mode})')
        except Exception as e:                       # noqa: BLE001
            self.get_logger().warn(f'화이트밸런스 설정 실패: {e}')

    def encode(self, frame):
        img = np.ascontiguousarray(frame)
        if img.ndim == 3 and img.shape[2] == 4:        # 4채널이면 앞 3채널만
            img = img[:, :, :3]
        if self.swap and img.ndim == 3:
            img = img[:, :, ::-1]
        if HAVE_CV2:
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            return buf.tobytes() if ok else None
        # Pillow 는 RGB 순서로 해석 -> OpenCV(BGR) 기준과 맞추기 위해 뒤집어서 넘김
        rgb = img[:, :, ::-1] if img.ndim == 3 else img
        out = io.BytesIO()
        PILImage.fromarray(rgb).save(out, format='JPEG', quality=self.quality)
        return out.getvalue()

    def tick(self):
        frame = self.cam.get_frame()
        data = None if frame is None else self.encode(frame)
        if data is None:
            # 조용히 끊기지 않게: 연속 실패를 세서 경고 (주행·비전은 stale 로 감지해 감속/정지)
            self.fail += 1
            if self.fail in (5, 50) or self.fail % 300 == 0:
                self.get_logger().warn(f'카메라 프레임 {"없음" if frame is None else "압축 실패"} {self.fail}회 연속')
            return
        if self.fail >= 5:
            self.get_logger().info(f'카메라 프레임 복구 ({self.fail}회 실패 후)')
        self.fail = 0
        self.shape = getattr(frame, 'shape', None)
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        msg.data = data
        self.pub.publish(msg)
        self.n += 1

    def report(self):
        dt = time.monotonic() - self.t0
        gains = ''
        try:
            md = self.cam.picam2.capture_metadata()
            cg = md.get('ColourGains')
            if cg:
                gains = f" | 지금 게인 빨강 {cg[0]:.2f} 파랑 {cg[1]:.2f}, 색온도 {md.get('ColourTemperature', '?')} K"
        except Exception:                            # noqa: BLE001
            pass
        self.get_logger().info(f'발행 {self.n / dt:.1f} fps | 프레임 크기 {self.shape}{gains}')
        self.n, self.t0 = 0, time.monotonic()


def main():
    rclpy.init()
    node = None
    try:
        node = PinkyCamPub()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.cam.close()          # 다음 프로그램이 카메라를 쓸 수 있도록 반드시 닫기
            except Exception:
                pass
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
