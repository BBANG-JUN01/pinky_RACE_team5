"""Pinky GP 비전 시험 공통 함수 (ROS 의존 없음, 단위: m, rad, s).

- image_to_bgr: sensor_msgs/Image -> OpenCV BGR (cv_bridge 없이)
- ArucoCompat: OpenCV 4.6(구 API) ~ 4.7+(ArucoDetector) 모두 지원
- marker_pose: 마커 네 모서리 -> 카메라 기준 위치 (solvePnP)
- count_red_lights / housing_visible: 출발등 적색 램프 개수, 신호등 판넬(파랑) 보임 여부
- StartLightFSM: 순차 점등 -> 전체 소등만 GO, 가림/끊김/순서 깨짐은 INVALID
"""
import math

import cv2
import numpy as np


# ---------------------------------------------------------------- image
def image_to_bgr(msg):
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    rows = buf.reshape(msg.height, msg.step)
    if enc in ('rgb8', 'bgr8'):
        img = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = rows[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc == 'mono8':
        return cv2.cvtColor(rows[:, :msg.width].copy(), cv2.COLOR_GRAY2BGR)
    raise ValueError(f'지원하지 않는 encoding: {msg.encoding}')


def camera_info_to_kd(info):
    K = np.array(info.k, dtype=np.float64).reshape(3, 3)
    D = np.array(info.d, dtype=np.float64) if len(info.d) else np.zeros(5)
    return K, D


# ---------------------------------------------------------------- aruco
class ArucoCompat:
    def __init__(self, dict_name='DICT_4X4_50'):
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('cv2.aruco 없음: opencv contrib 모듈이 필요합니다')
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self._det = cv2.aruco.ArucoDetector(self.dictionary, cv2.aruco.DetectorParameters())
        else:
            self._det = None
            self._params = cv2.aruco.DetectorParameters_create()

    def detect(self, gray):
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self._params)
        if ids is None:
            return [], []
        return list(corners), [int(i) for i in ids.flatten()]

    def generate(self, marker_id, px):
        if hasattr(cv2.aruco, 'generateImageMarker'):
            return cv2.aruco.generateImageMarker(self.dictionary, marker_id, px)
        return cv2.aruco.drawMarker(self.dictionary, marker_id, px)


def marker_pose(corner, size_m, K, D):
    """반환: dict(forward, left, up, distance [m], bearing_deg) 또는 None.
    카메라 광학 좌표(x 오른쪽, y 아래, z 앞)를 로봇 감각(앞/왼쪽/위)으로 바꿔 표시."""
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    img = np.asarray(corner, dtype=np.float32).reshape(4, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    x, y, z = (float(v) for v in tvec.flatten())
    return {
        'forward': z, 'left': -x, 'up': -y,
        'distance': math.sqrt(x * x + y * y + z * z),
        'bearing_deg': math.degrees(math.atan2(-x, z)),
    }


# ---------------------------------------------------------------- start light
def _crop(img, roi):
    if roi is None:
        return img
    x, y, w, h = roi
    return img[y:y + h, x:x + w]


def count_red_lights(bgr, roi=None, min_area=30):
    hsv = cv2.cvtColor(_crop(bgr, roi), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 120, 120), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 120, 120), (180, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    return sum(1 for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area)


def housing_visible(bgr, roi=None, min_area=500):
    """신호등 판넬(파랑)이 보이는지. 가려지면 소등과 구분하기 위해 사용."""
    hsv = cv2.cvtColor(_crop(bgr, roi), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (100, 150, 80), (130, 255, 255))
    return int(cv2.countNonZero(mask)) >= min_area


def phone_start_light(bgr, n_max=5, smin=190, vmin=190, min_lamp=60, dark_v=70, min_housing=1500):
    """실물(휴대폰 화면) 출발등. 반환 (켜진 램프 수, 판넬 보임 여부).
    판넬 = 검은 사각형(휴대폰 화면), 램프 = 그 안의 둥근 빨강~주황 점.
    11-25 실물 영상: 가까우면 램프가 주황(H 11~24)으로 떠서 H 0~26 까지 받음 (노랑 깃발 H 28~29), 바닥 반사는 채도가 낮아 제외."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    dark = cv2.morphologyEx((hsv[..., 2] < dark_v).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, _, st, _ = cv2.connectedComponentsWithStats(dark)
    best = None
    for k in range(1, n):
        x, y, w, h, a = st[k]
        if a >= min_housing and a / float(w * h) >= 0.55 and 0.8 < w / float(h) < 3.5 and (best is None or a > best[4]):
            best = st[k]
    if best is None:
        return 0, False
    hx, hy, hw, hh = best[:4]
    m = (((hsv[..., 0] <= 26) | (hsv[..., 0] >= 165)) & (hsv[..., 1] >= smin) & (hsv[..., 2] >= vmin)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    count = 0
    for k in range(1, n):
        x, y, w, h, a = st[k]
        cx, cy = cen[k]
        if a < min_lamp or a / float(w * h) < 0.5 or not 0.6 < w / float(h) < 1.7:
            continue
        if hx <= cx <= hx + hw and hy <= cy <= hy + hh:      # 판넬 안의 점만 (바닥 반사 제외)
            count += 1
    return min(count, n_max + 1), True


class StartLightFSM:
    IDLE, COUNTING, ARMED, GO, INVALID = 'IDLE', 'COUNTING', 'ARMED', 'GO', 'INVALID'

    def __init__(self, n_lights=5, stable_frames=3, stale_sec=0.5, auto_recover_sec=0.0, housing_miss_frames=3):
        self.n = n_lights
        self.housing_miss_frames = max(1, int(housing_miss_frames))   # 판넬이 N프레임 연속 안 보여야 무효
        self.auto_recover_sec = auto_recover_sec
        self.stable_frames = stable_frames
        self.stale_sec = stale_sec
        self.reset()

    def reset(self):
        self.state = self.IDLE
        self.reason = ''
        self.lit = 0
        self.go_time = None
        self._cand = None
        self._cand_frames = 0
        self._off_since = None
        self._housing_miss = 0
        self.last_frame_time = None

    def _invalid(self, reason):
        self.state, self.reason = self.INVALID, reason

    def update(self, raw_count, housing, t):
        """t: 프레임 시각 [s]. 반환: 현재 state."""
        self.last_frame_time = t
        if self.state == self.INVALID and self.auto_recover_sec > 0:
            # 무효 후 판넬이 보이고 전부 꺼진 상태가 이어지면 다음 시퀀스를 다시 받음 (GO 는 리셋 전까지 유지)
            if housing and raw_count == 0:
                if self._off_since is None:
                    self._off_since = t
                elif t - self._off_since >= self.auto_recover_sec:
                    self.reset()
                    self.reason = 'recovered'
                    return self.state
            else:
                self._off_since = None
        if self.state in (self.GO, self.INVALID):
            return self.state
        if not housing:
            self._housing_miss += 1
            if self.state in (self.COUNTING, self.ARMED) and self._housing_miss >= self.housing_miss_frames:
                self._invalid('housing_lost')      # 가림/시야 이탈: 소등 관측으로 보지 않음
            return self.state
        self._housing_miss = 0
        if raw_count == self._cand:
            self._cand_frames += 1
        else:
            self._cand, self._cand_frames = raw_count, 1
        if self._cand_frames < self.stable_frames:
            return self.state
        c = self._cand
        if self.state == self.IDLE:
            if c == 1:
                self.state, self.lit, self.reason = self.COUNTING, 1, ''
            elif c > 1:
                self.reason = 'joined_mid_sequence'   # 중간부터 본 점등은 인정하지 않음
        elif self.state == self.COUNTING:
            if c == self.lit:
                pass
            elif c == self.lit + 1:
                self.lit = c
                if c == self.n:
                    self.state = self.ARMED
            else:
                self._invalid(f'sequence_broken({self.lit}->{c})')
        elif self.state == self.ARMED:
            if c == 0:
                self.state, self.go_time = self.GO, t
            elif c != self.n:
                self._invalid(f'partial_off({c})')
        return self.state

    def check_stale(self, now):
        if self.state in (self.COUNTING, self.ARMED) and self.last_frame_time is not None \
                and now - self.last_frame_time > self.stale_sec:
            self._invalid('stale_image')
        return self.state
