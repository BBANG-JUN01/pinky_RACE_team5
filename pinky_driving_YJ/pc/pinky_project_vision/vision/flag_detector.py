#!/usr/bin/env python3
"""[비전] 깃발 인식 노드: yellow / green / red / checker.

입력: 카메라 영상 (시뮬: /camera/image_raw Image, 실물: compressed:=true 로 /camera/image_raw/compressed)
출력: /vision/flag (std_msgs/String, JSON)
  {'flag': 확정 깃발(red>checker>yellow>green, 없으면 null), 'race_flag': NORMAL|YELLOW|RED|CHECKERED,
   'reason', 'seen': [이번 프레임 검출 목록(type, box, distance, bearing_deg)], 'stale': 영상 끊김 여부}
race_flag 는 비전 시험용 데모 상태(레드 고정, 그린은 옐로만 해제). 실제 규칙 적용은 판단 파트(C).
재시험(상태 초기화): ros2 topic pub --once /vision/flag_reset std_msgs/msg/Empty {}

실행 예 (시뮬)
  python3 flag_detector.py --ros-args -p use_sim_time:=true
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from flag_logic import FlagFSM, detect_flags, set_geometry
from person_logic import quat_to_mat
from vision_common import image_to_bgr

COLORS = {'red': (0, 0, 255), 'yellow': (0, 220, 255), 'green': (0, 200, 0), 'checker': (255, 0, 255)}


class FlagDetector(Node):
    def __init__(self):
        super().__init__('flag_detector')
        p = self.declare_parameter
        p('compressed', False); p('image_topic', ''); p('hfov_deg', 55.0)   # 11-25 실측 55° (시뮬 카메라는 66 을 직접 지정)
        p('min_area', 1200); p('window', 6); p('need', 4); p('show', True); p('stale_sec', 1.0)
        p('base_frame', 'base_footprint'); p('camera_frame', '')
        p('max_dist', 0.0); p('min_height', 0.09); p('max_height', 0.45)     # 깃발 판 중심 높이 허용 범위 [m]
        # 실제 깃발 크기 (거리 계산/체커 칸 수). 기본값 = flag_sim.py 깃발. 레이스 트랙: 0.08 0.06 0.016
        p('flag_w', 0.16); p('flag_h', 0.12); p('checker_sq', 0.03); p('checker_cols', 5); p('checker_rows', 4)
        # 실물(11-25 실측): flag_w 0.07 flag_h 0.06 checker_sq 0.015 checker_cols 7 checker_rows 4, 판 중심 약 9~10 cm
        # 실물 카메라는 아래로 약 9° 숙여져 있는데 bringup TF 는 0° -> cam_tilt_deg 로 보정 (TF 에 더함)
        p('cam_tilt_deg', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.compressed, self.hfov, self.min_area, self.show = g('compressed'), math.radians(g('hfov_deg')), \
            g('min_area'), g('show')
        topic = g('image_topic') or ('camera/image_raw/compressed' if self.compressed else 'camera/image_raw')
        self.fsm = FlagFSM(g('window'), g('need'), g('stale_sec'))
        set_geometry(g('flag_w'), g('flag_h'), g('checker_sq'), g('checker_cols'), g('checker_rows'))   # 시뮬은 실시간보다 느려 0.5초 공백이 가끔 생김
        self.base, self.cam_override = g('base_frame'), g('camera_frame')
        self.hrange = (g('min_height'), g('max_height'))
        self.max_dist = float(g('max_dist'))
        t = math.radians(g('cam_tilt_deg'))
        self.R_tilt = np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_warned = False
        self.pub = self.create_publisher(String, 'vision/flag', 10)
        self.create_subscription(CompressedImage if self.compressed else Image, topic, self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Empty, 'vision/flag_reset', self.on_reset, 10)
        # 끊김 검사는 실제 시계(steady)로: sim time 은 시뮬레이션이 멈추면 같이 멈춤
        self.create_timer(0.2, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.prev, self.was_stale, self.last_reset = None, False, 0.0
        self.get_logger().info(f'영상 {topic} | 화각 {g("hfov_deg")}° | 확정: 최근 {g("window")}프레임 중 {g("need")}회')

    def on_reset(self, _):
        now = time.monotonic()
        if now - self.last_reset < 1.0:        # flag_sim 이 같은 리셋을 3번 보냄 -> 한 번만 처리
            return
        self.last_reset = now
        self.fsm.reset()
        self.prev = None
        self.get_logger().info('리셋 -> NORMAL')

    def on_image(self, msg):
        if self.compressed:
            bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            bgr = image_to_bgr(msg)
        if bgr is None:
            return
        fx = (bgr.shape[1] / 2) / math.tan(self.hfov / 2)
        T_bc = self.lookup(self.base, self.cam_override or msg.header.frame_id or 'front_camera_link')
        if T_bc is not None:
            T_bc = (T_bc[0] @ self.R_tilt, T_bc[1])          # 카메라 숙임 보정 (아래로 +)
        if T_bc is None and not self.tf_warned:
            self.get_logger().warn('TF 없음: 높이 검사 없이 진행 (바닥 색 물체를 깃발로 볼 수 있음)')
            self.tf_warned = True
        dets = detect_flags(bgr, fx, self.min_area, T_bc, self.hrange)
        if self.max_dist > 0:
            # User 11-27: a flag counts only within max_dist (0.5 m) and acts at once there.
            dets = [d for d in dets if d.get('distance') is not None and d['distance'] <= self.max_dist]
        self.fsm.update({d['type'] for d in dets}, time.monotonic())
        self.emit(dets, stale=False)
        if self.show:
            self.draw(bgr, dets)

    def lookup(self, target, source):
        try:
            tr = self.tf.lookup_transform(target, source, Time()).transform
        except Exception:
            return None
        q, t = tr.rotation, tr.translation
        return quat_to_mat(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def on_timer(self):
        stale = self.fsm.stale(time.monotonic())
        if stale and not self.was_stale and self.fsm.last_t is not None:
            self.get_logger().warn('영상 끊김(stale) -> 깃발 판단 불가')
        self.was_stale = stale and self.fsm.last_t is not None
        if self.was_stale:
            self.emit([], stale=True)

    def emit(self, dets, stale):
        data = {'flag': None if stale else self.fsm.flag, 'race_flag': self.fsm.race_flag,
                'reason': self.fsm.reason, 'stale': stale, 'seen': dets}
        self.pub.publish(String(data=json.dumps(data)))
        key = (data['flag'], data['race_flag'], data['reason'], stale)
        if key == self.prev:
            return
        self.prev = key
        near = ', '.join(f"{d['type']} {d['distance']}m {d['bearing_deg']:+.0f}°" for d in dets) or '없음'
        txt = f"확정 깃발: {data['flag']} | 경기 상태: {data['race_flag']} ({data['reason']}) | 이번 프레임: {near}"
        # rclpy 는 같은 호출 위치에서 로그 등급을 바꾸면 에러 -> 등급별로 호출 위치 분리
        if data['race_flag'] in ('RED', 'YELLOW'):
            self.get_logger().warn(txt)
        else:
            self.get_logger().info(txt)

    def draw(self, bgr, dets):
        for d in dets:
            x1, y1, x2, y2 = d['box']
            col = COLORS[d['type']]
            cv2.rectangle(bgr, (x1, y1), (x2, y2), col, 3)
            cv2.putText(bgr, f"{d['type']} {d['distance']}m", (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        txt = f"flag={self.fsm.flag}  race={self.fsm.race_flag}  {self.fsm.reason}"
        cv2.putText(bgr, txt, (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
        cv2.putText(bgr, txt, (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        if bgr.shape[1] > 960:
            bgr = cv2.resize(bgr, None, fx=0.6, fy=0.6)
        cv2.imshow('flag_detector', bgr)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = FlagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
