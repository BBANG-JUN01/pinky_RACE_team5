"""깃발 인식 로직 (ROS 의존 없음, 단위: m, rad, s).

깃발 4종: yellow / green / red (단색 판) + checker (흑백 체커 판).
- detect_color_flags: HSV 색 마스크 -> 사각형에 가까운 큰 덩어리만 깃발로 인정
  (출발등 램프처럼 작은 빨간 점, 바닥의 작은 물체는 면적/모양으로 제외)
- detect_checker: 흑백이 번갈아 나오는 격자 -> OpenCV 체스보드 코너 검출 (+ 실패 시 흑백 칸 개수 방식)
- FlagFSM: 프레임별 결과를 묶어 '확정 깃발'로 만들고(깜빡임 제거), 경기 깃발 상태 데모를 갱신
  우선순위 red > checker > yellow > green. red 는 고정(그린으로 해제 불가), green 은 yellow 만 해제.
  (실제 경기 규칙 적용은 판단 파트(C)의 몫. 여기 상태는 비전 시험용 데모)
"""
import math
from collections import deque

import cv2
import numpy as np

FLAG_W, FLAG_H = 0.16, 0.12        # 단색 깃발 판 크기 [m]
CHECKER_SQ = 0.03                  # 체커 칸 한 변 [m]
CHECKER_COLS, CHECKER_ROWS = 5, 4  # 체커 칸 수 -> 안쪽 코너 (4, 3)
PRIORITY = ['red', 'checker', 'yellow', 'green']



def set_geometry(flag_w=None, flag_h=None, checker_sq=None, checker_cols=None, checker_rows=None):
    """실제 깃발 크기로 바꾸기 (거리 계산, 체커 칸 수). 지정한 값만 바뀜."""
    global FLAG_W, FLAG_H, CHECKER_SQ, CHECKER_COLS, CHECKER_ROWS
    FLAG_W = flag_w or FLAG_W
    FLAG_H = flag_h or FLAG_H
    CHECKER_SQ = checker_sq or CHECKER_SQ
    CHECKER_COLS = checker_cols or CHECKER_COLS
    CHECKER_ROWS = checker_rows or CHECKER_ROWS


# H(0~180), S, V 범위. 여러 범위는 OR
HSV_RANGES = {
    # 실물 깃발(11-23, 화이트밸런스 고정 후) 측정: 빨강 H 173~174, 노랑 28~29, 초록 81~82 -> 경계에서 여유를 둠
    'red': [((0, 110, 60), (8, 255, 255)), ((165, 110, 60), (180, 255, 255))],
    'yellow': [((18, 110, 80), (35, 255, 255))],
    'green': [((45, 90, 50), (92, 255, 255))],
}


def _box_info(x, y, w, h, fx, cx, real_h):
    dist = fx * real_h / h if h > 0 else None
    bearing = math.degrees(math.atan2(-((x + w / 2) - cx), fx))
    return [int(x), int(y), int(x + w), int(y + h)], (round(dist, 2) if dist else None), round(bearing, 1)


def lamp_cores(bgr, smin=190, vmin=190, min_area=25):
    """밝고 채도 높은 '둥근' 빨강~주황 점 목록 [(x, y, w, h)]. 휴대폰 출발등 램프 판별용."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = (((hsv[..., 0] <= 26) | (hsv[..., 0] >= 165)) & (hsv[..., 1] >= smin) & (hsv[..., 2] >= vmin)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, st, _ = cv2.connectedComponentsWithStats(m)
    out = []
    for k in range(1, n):
        x, y, w, h, a = st[k]
        if a >= min_area and a / float(w * h) >= 0.5 and 0.6 < w / float(h) < 1.7:
            out.append((int(x), int(y), int(w), int(h)))
    return out


def detect_color_flags(bgr, fx, min_area=1200, min_fill=0.75, aspect=(0.6, 2.6)):
    """반환: [{'type','box','area','distance','bearing_deg'}]. 거리는 판 높이 FLAG_H 기준 근사."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    cx = bgr.shape[1] / 2
    kernel = np.ones((5, 5), np.uint8)
    out = []
    for name, ranges in HSV_RANGES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, lo, hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            (_, _), (rw, rh), _ = cv2.minAreaRect(c)
            if rw * rh <= 0 or area / (rw * rh) < min_fill:      # 사각형 판이 아니면 제외
                continue
            x, y, w, h = cv2.boundingRect(c)
            if not (aspect[0] <= w / h <= aspect[1]):
                continue
            (_, _), rad = cv2.minEnclosingCircle(c)
            if area / (math.pi * rad * rad + 1e-6) > 0.78:      # 원형 = 출발등 램프 (사각 판은 0.64 이하)
                continue
            # 휴대폰 출발등: 빨간 덩어리 안에 둥근 램프가 2개 이상이면 깃발이 아님 (11-25 실물 영상)
            if name in ('red', 'yellow') and len(lamp_cores(bgr[y:y + h, x:x + w])) >= 2:
                continue
            box, dist, bearing = _box_info(x, y, w, h, fx, cx, FLAG_H)
            out.append({'type': name, 'box': box, 'area': int(area), 'distance': dist, 'bearing_deg': bearing})
    return out


def _checker_by_corners(gray, fx, cx, roi):
    """후보 영역(roi) 안에서만 체스보드 코너 검출 (전체 영상에서 하면 보드가 없을 때 수 초 걸림)."""
    x1, y1, x2, y2 = roi
    crop = gray[y1:y2, x1:x2]
    if crop.size == 0:
        return None
    pattern = (CHECKER_COLS - 1, CHECKER_ROWS - 1)
    if min(pattern) < 3:          # OpenCV 코너 검출은 안쪽 코너 3 x 3 이상 필요 -> 칸 묶음 결과만 사용
        return None
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, corners = cv2.findChessboardCorners(crop, pattern, flags)
    if not ok:
        return None
    pts = corners.reshape(-1, 2) + (x1, y1)
    # 코너 순서(행/열 방향)는 검출 결과마다 다를 수 있어 순서에 의존하지 않는 값 사용:
    # 세로 범위 = (안쪽 코너 행 수 - 1) 칸. 깃발은 세워져 있어 세로 크기는 좌우 기울기 영향이 적음
    span = pts.max(axis=0) - pts.min(axis=0)
    sq_y = float(span[1] / (pattern[1] - 1))
    sq_x = float(span[0] / (pattern[0] - 1))
    bx1, by1 = pts.min(axis=0) - (sq_x, sq_y)
    bx2, by2 = pts.max(axis=0) + (sq_x, sq_y)
    box, _, bearing = _box_info(bx1, by1, bx2 - bx1, by2 - by1, fx, cx, 1.0)
    dist = fx * CHECKER_SQ / sq_y if sq_y > 0 else None     # 세로 칸 크기는 좌우 기울기 영향이 적음
    return {'type': 'checker', 'box': box, 'distance': round(dist, 2) if dist else None,
            'bearing_deg': bearing, 'method': 'corners'}


def _checker_by_cells(gray, fx, cx, min_cell=40):
    """검은 칸 덩어리들이 격자처럼 모여 있는지로 체커 후보 판단.
    가까우면 칸이 커서 작은 블록 임계값으로는 칸 안쪽이 비므로 블록 크기를 두 가지로 시도."""
    for block in (31, 101):
        r = _cells_once(gray, fx, cx, min_cell, block)
        if r:
            return r
    return None


def _cells_once(gray, fx, cx, min_cell, block):
    bw = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block, 15)
    n, _, st, cen = cv2.connectedComponentsWithStats(bw, connectivity=4)   # 대각선으로 닿은 칸은 분리
    cells = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if a < min_cell or not (0.5 <= w / h <= 2.0) or a / (w * h) < 0.7:
            continue
        cells.append((cen[i][0], cen[i][1], w, h))
    if len(cells) < 6:
        return None
    cells = np.array(cells)
    best = None
    for c in cells:                                    # 비슷한 크기의 검은 칸이 가까이 모인 묶음 찾기
        size = (c[2] + c[3]) / 2
        same = cells[(np.abs((cells[:, 2] + cells[:, 3]) / 2 - size) < 0.35 * size)
                     & (np.abs(cells[:, 0] - c[0]) < 5 * size) & (np.abs(cells[:, 1] - c[1]) < 4 * size)]
        if best is None or len(same) > len(best[0]):
            best = (same, size)
    same, size = best
    need = (CHECKER_COLS * CHECKER_ROWS) // 2 - 2       # 10칸 중 8칸 이상
    if len(same) < need:
        return None
    x1, y1 = same[:, 0].min() - size, same[:, 1].min() - size
    x2, y2 = same[:, 0].max() + size, same[:, 1].max() + size
    box, _, bearing = _box_info(x1, y1, x2 - x1, y2 - y1, fx, cx, 1.0)
    return {'type': 'checker', 'box': box, 'distance': round(float(fx * CHECKER_SQ / size), 2),
            'bearing_deg': bearing, 'method': 'cells'}


def _checker_by_texture(bgr, fx):
    """손으로 그린 실물 체커기용: 검은 칸들이 모서리끼리 붙어 한 덩어리가 되므로 칸을 셀 수 없음.
    대신 '검은 덩어리 안에서 흑백이 가로로 여러 번, 세로로 몇 번 바뀌고 채도가 낮은' 영역을 찾음.
    거리는 판 세로 크기(칸 세로 x 줄 수)로 계산."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    sat_img = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:, :, 1]
    board_h = CHECKER_SQ * CHECKER_ROWS
    best = None
    for block in (31, 101):
        bw = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block, 15)
        n, lab, st, _ = cv2.connectedComponentsWithStats(bw, connectivity=8)
        for i in range(1, n):
            x, y, w, h, a = st[i]
            if a < 120 or w < 14 or h < 10 or not (0.15 <= a / (w * h) <= 0.65):
                continue
            m = lab[y:y + h, x:x + w] == i
            rows = np.where(m.mean(1) > 0.15)[0]          # 막대(가는 세로 줄)만 있는 줄은 빼기
            if len(rows) < 6:
                continue
            y0, y1 = rows.min(), rows.max() + 1
            m = m[y0:y1]
            cols = np.where(m.mean(0) > 0.1)[0]
            x0, x1 = cols.min(), cols.max() + 1
            m = m[:, x0:x1]
            H, W = m.shape
            if not (0.8 <= W / H <= 2.5) or not (0.3 <= m.mean() <= 0.65):
                continue
            trh_rows = np.abs(np.diff(m.astype(np.int8), axis=1)).sum(1)
            trv_cols = np.abs(np.diff(m.astype(np.int8), axis=0)).sum(0)
            # 줄 대부분에서 흑백이 여러 번 바뀌어야 함 (손 그림자·글자처럼 일부만 바뀌는 것 제외)
            rows_ok = (trh_rows >= CHECKER_COLS - 2).mean()
            cols_ok = (trv_cols >= CHECKER_ROWS - 1).mean()
            # 흰 칸은 밝고 채도가 낮아야 함 (손·피부·색 깃발 제외)
            patch = bgr[y + y0:y + y1, x + x0:x + x1]
            hsvp = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
            light = ~m
            if light.sum() < 20:
                continue
            white_v = np.median(hsvp[:, :, 2][light])
            white_s = np.median(hsvp[:, :, 1][light])
            dark_v = np.median(hsvp[:, :, 2][m])
            dark_s = np.median(hsvp[:, :, 1][m])        # 검은 칸(잉크)은 채도가 낮음. 손 그림자(피부)는 높음
            if rows_ok >= 0.5 and cols_ok >= 0.4 and white_s < 45 and white_v > 140 and white_v - dark_v > 70 \
                    and dark_v < 115 and dark_s < 95:
                if best is None or H * W > best[0]:
                    bx, by = int(x + x0), int(y + y0)
                    box, _, bearing = _box_info(bx, by, W, H, fx, gray.shape[1] / 2, 1.0)
                    best = (H * W, {'type': 'checker', 'box': box, 'distance': round(float(fx * board_h / H), 2),
                                    'bearing_deg': bearing, 'method': 'texture'})
        if best:
            return best[1]
    return None


def detect_checker(bgr, fx):
    """1) 검은 칸 묶음으로 후보 찾기(빠름) 2) 후보 주변에서 코너 검출로 확인/거리 정밀화.
    코너 검출이 실패해도(멀거나 기울어짐) 칸 묶음 결과는 인정."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    cx = w / 2
    cand = _checker_by_cells(gray, fx, cx)
    if cand is None:
        return _checker_by_texture(bgr, fx)          # 실물(손으로 그린 체커): 칸이 붙어 있어 무늬로 판단
    x1, y1, x2, y2 = cand['box']
    px, py = (x2 - x1) // 3 + 8, (y2 - y1) // 3 + 8
    roi = (max(0, x1 - px), max(0, y1 - py), min(w, x2 + px), min(h, y2 + py))
    return _checker_by_corners(gray, fx, cx, roi) or cand


def flag_center_height(det, fx, cx, cy, R_bc, t_bc):
    """판 크기로 구한 거리 + 박스 중심 방향 -> 판 중심의 바닥 위 높이 [m] (base 프레임).
    카메라 link 프레임: x 앞, y 왼쪽, z 위. R_bc, t_bc: 카메라 -> base."""
    if not det.get('distance'):
        return None
    x1, y1, x2, y2 = det['box']
    u, v = (x1 + x2) / 2, (y1 + y2) / 2
    p_c = det['distance'] * np.array([1.0, -(u - cx) / fx, -(v - cy) / fx])
    return float((R_bc @ p_c + t_bc)[2])


def detect_flags(bgr, fx, min_area=1200, T_bc=None, height_range=(0.09, 0.45)):
    """T_bc(카메라->base 변환)가 있으면 '깃발 판 높이' 검사로 바닥의 색 물체(콘, 상자)를 제외.
    깃발 판은 바닥에서 떠 있어(판 중심 약 0.18 m) 크기로 구한 거리와 화면 높이가 맞아야 함."""
    dets = detect_color_flags(bgr, fx, min_area=min_area)
    chk = detect_checker(bgr, fx)
    if chk:
        dets.append(chk)
    if T_bc is None:
        return dets
    h, w = bgr.shape[:2]
    out = []
    for d in dets:
        z = flag_center_height(d, fx, w / 2, h / 2, *T_bc)
        d['height'] = None if z is None else round(z, 3)
        if z is None or height_range[0] <= z <= height_range[1]:
            out.append(d)
    return out


class FlagFSM:
    """프레임별 '보인 깃발' -> 확정 깃발(최근 window 프레임 중 need 이상) + 경기 깃발 상태 데모.
    race_flag: NORMAL / YELLOW / RED(고정) / CHECKERED(고정, RED 만 덮어씀)."""

    def __init__(self, window=6, need=4, stale_sec=0.5):
        self.window, self.need, self.stale_sec = window, need, stale_sec
        self.reset()

    def reset(self):
        self.hist = deque(maxlen=self.window)
        self.confirmed = set()
        self.flag = None
        self.race_flag = 'NORMAL'
        self.reason = ''
        self.last_t = None

    def update(self, seen_types, t):
        self.last_t = t
        self.hist.append(set(seen_types))
        counts = {k: sum(k in s for s in self.hist) for k in PRIORITY}
        conf = set()
        for k in PRIORITY:
            if counts[k] >= self.need or (k in self.confirmed and counts[k] > 0):   # 확정 후엔 한 번이라도 보이면 유지
                conf.add(k)
        self.confirmed = conf
        self.flag = next((k for k in PRIORITY if k in conf), None)
        self._race(conf)
        return self.flag

    def _race(self, conf):
        if self.race_flag == 'RED':
            if 'green' in conf:
                self.reason = 'green_ignored_after_red'
            return
        if 'red' in conf:
            self.race_flag, self.reason = 'RED', 'red_flag'
        elif self.race_flag == 'CHECKERED':
            return
        elif 'checker' in conf:
            self.race_flag, self.reason = 'CHECKERED', 'checker_flag'
        elif 'yellow' in conf:
            self.race_flag, self.reason = 'YELLOW', 'yellow_flag'
        elif 'green' in conf and self.race_flag == 'YELLOW':
            self.race_flag, self.reason = 'NORMAL', 'green_clears_yellow'

    def stale(self, now):
        return self.last_t is None or now - self.last_t > self.stale_sec
