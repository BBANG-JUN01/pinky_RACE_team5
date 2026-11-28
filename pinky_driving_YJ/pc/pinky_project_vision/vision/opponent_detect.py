#!/usr/bin/env python3
"""[노트북에서 실행, .venv_yolo] 실물 핑키: 학습한 YOLO 로 상대 핑키 찾기 + 라이다 거리.

입력 (로봇에서 발행)
  /camera/image_raw/compressed : pinky_cam_pub.py
  /scan, /tf, /tf_static       : bringup_robot.launch.xml (라이다 + 로봇 모델 TF)
처리
  YOLO 박스 -> 박스 가로 범위에 들어오는 라이다 점 중 가장 가까운 묶음 = 상대 핑키 거리 (lidar)
  라이다 연관이 안 되면 박스 아래(바퀴 닿는 곳) 기준 카메라 바닥 거리 (cam, 참고용)
화면/로그: 박스마다 신뢰도, 거리, 좌우 위치. 1초마다 요약 로그.
실물 카메라는 camera_info 가 없어 수평 화각(hfov_deg)으로 초점거리를 계산한다 (실측 후 조정).

실행 예
  python opponent_detect.py --ros-args -p model:=/home/admin1/pinky_worlds/yolo_data/runs/pinky_v1/weights/best.pt
  11-25 실측 반영: -p hfov_deg:=55.0 -p cam_tilt_deg:=9.0 (카메라 아래로 9° 숙임, 높이 6.5 cm)
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from ultralytics import YOLO

from person_logic import (associate_box, camera_estimate, check_consistency, project_u,
                          quat_to_mat, scan_to_points, transform)
from vision_common import image_to_bgr


class OpponentDetect(Node):
    def __init__(self):
        super().__init__('opponent_detect')
        p = self.declare_parameter
        p('model', 'best.pt'); p('conf', 0.4); p('hfov_deg', 55.0)
        p('image_topic', 'camera/image_raw/compressed'); p('base_frame', 'base_footprint')
        p('camera_frame', ''); p('show', True); p('consistency', True)
        p('compressed', True); p('scan_topic', 'scan')
        p('cam_tilt_deg', 0.0)   # 카메라 숙임 보정 [deg] (TF 에 더함, 실물 9)   # 시뮬: compressed:=false, 토픽은 /robot_a/... 로
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.model = YOLO(g('model'))
        self.conf, self.hfov, self.base, self.show = g('conf'), math.radians(g('hfov_deg')), g('base_frame'), g('show')
        self.cam_frame_override = g('camera_frame')
        self.consistency = g('consistency')
        t = math.radians(g('cam_tilt_deg'))
        self.R_tilt = np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.scan, self.scan_t, self.img, self.new = None, None, None, False
        self.compressed = g('compressed')
        self.create_subscription(CompressedImage if self.compressed else Image, g('image_topic'), self.on_img,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, 'vision/opponent', 10)
        self.create_timer(0.05, self.step)
        self.last_log, self.n, self.t0 = 0.0, 0, time.monotonic()
        self.get_logger().info(f"모델 {g('model')} | 영상 {g('image_topic')} | 라이다 {g('scan_topic')} | "
                               f"화각 {g('hfov_deg')}°")

    def on_img(self, m):
        self.img, self.new = m, True

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()

    def lookup(self, target, source):
        try:
            tr = self.tf.lookup_transform(target, source, Time()).transform
        except Exception:
            return None
        q, t = tr.rotation, tr.translation
        return quat_to_mat(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def step(self):
        if not self.new:
            return
        self.new = False
        m = self.img
        bgr = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR) if self.compressed else image_to_bgr(m)
        if bgr is None:
            return
        h, w = bgr.shape[:2]
        fx = fy = (w / 2) / math.tan(self.hfov / 2)
        cx, cy = w / 2, h / 2
        res = self.model.predict(bgr, conf=self.conf, verbose=False)[0]
        boxes = [(tuple(float(v) for v in b), float(c))
                 for b, c in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy())]

        cam_frame = self.cam_frame_override or m.header.frame_id or 'front_camera_link'
        scan_ok = self.scan is not None and time.monotonic() - self.scan_t < 0.5
        T_cb = self.lookup(cam_frame, self.base)
        T_bc = self.lookup(self.base, cam_frame)
        T_bl = self.lookup(self.base, self.scan.header.frame_id) if scan_ok else None
        if T_cb and T_bc:      # 숙임 보정
            T_cb = (self.R_tilt.T @ T_cb[0], self.R_tilt.T @ T_cb[1])
            T_bc = (T_bc[0] @ self.R_tilt, T_bc[1])
        u = p_b = None
        if scan_ok and T_cb and T_bl:
            p_b = transform(scan_to_points(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                                           self.scan.range_min, self.scan.range_max), *T_bl)
            u = project_u(transform(p_b, *T_cb), fx, cx)

        dets = []
        for box, c in boxes:
            d = {'confidence': round(c, 3), 'box': [round(v, 1) for v in box]}
            if u is not None:
                lid = associate_box(box, u, p_b)
                cam = camera_estimate(box, h, fx, fy, cx, cy, *T_bc) if T_bc else \
                    {'cam_forward': None, 'cam_lateral': None, 'feet_cut': False}
                d.update(check_consistency(lid, cam) if self.consistency else {**lid, **cam, 'lidar_mismatch': False})
                d['y2'] = round(box[3], 1)
            dets.append(d)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pub.publish(String(data=json.dumps({'stamp': stamp, 'opponents': dets})))
        self.n += 1

        now = time.monotonic()
        if now - self.last_log >= 1.0:
            fps = self.n / (now - self.t0); self.n, self.t0, self.last_log = 0, now, now
            status = '라이다 OK' if u is not None else ('라이다 없음' if not scan_ok else 'TF 없음(bringup 확인)')
            if not dets:
                self.get_logger().info(f'[{fps:.1f} fps | {status}] 상대 핑키 없음')
            for d in dets:
                camtxt = f"카메라 추정 {d['cam_forward']:.2f} m" if d.get('cam_forward') is not None else \
                    ('카메라 추정 없음(박스가 화면 아래에 닿음)' if d.get('feet_cut') else '카메라 추정 없음')
                if d.get('range_valid'):
                    txt = f"라이다 거리 {d['forward']:.2f} m, 좌우 {d['lateral']:+.2f} m | {camtxt}"
                elif d.get('lidar_mismatch'):
                    txt = (f"[불일치로 라이다 버림] 라이다 {d['forward']:.2f} m vs {camtxt} "
                           f"(박스 아래 y={d['y2']:.0f})")
                elif d.get('cam_forward') is not None:
                    txt = f"라이다 연관 실패 -> 카메라 추정 {d['cam_forward']:.2f} m (참고용)"
                else:
                    txt = '거리 없음'
                self.get_logger().info(f"[{fps:.1f} fps | {status}] 핑키 신뢰도 {d['confidence']:.2f} | {txt}")

        if self.show:
            for d in dets:
                x1, y1, x2, y2 = (int(v) for v in d['box'])
                if d.get('range_valid'):
                    lab, col = f"pinky {d['confidence']:.2f} | lidar {d['forward']:.2f}m L{d['lateral']:+.2f}", (0, 255, 0)
                elif d.get('lidar_mismatch'):
                    lab, col = (f"pinky {d['confidence']:.2f} | MISMATCH lidar {d['forward']:.2f} / "
                                f"cam {d['cam_forward']:.2f}m"), (255, 0, 255)
                elif d.get('cam_forward') is not None:
                    lab, col = f"pinky {d['confidence']:.2f} | cam {d['cam_forward']:.2f}m", (0, 200, 255)
                else:
                    lab, col = f"pinky {d['confidence']:.2f} | dist ?", (0, 0, 255)
                cv2.rectangle(bgr, (x1, y1), (x2, y2), col, 2)
                cv2.putText(bgr, lab, (x1, max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
            cv2.imshow('opponent_detect', bgr if bgr.shape[1] <= 960 else cv2.resize(bgr, None, fx=0.6, fy=0.6))
            cv2.waitKey(1)


def main():
    rclpy.init()
    node = OpponentDetect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
