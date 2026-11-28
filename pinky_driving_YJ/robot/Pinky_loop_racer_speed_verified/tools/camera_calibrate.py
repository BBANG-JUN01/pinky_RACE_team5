#!/usr/bin/env python3
"""(선택) 체커보드로 카메라 내부 파라미터 보정. 없어도 동작하지만 마커 위치가 더 정확해집니다.

체커보드(내부 코너 9x6, 칸 25 mm 기본)를 인쇄해 카메라 앞에서 각도/거리를 바꿔 가며 보여 주세요.
코너가 잡힌 장면 20장이 모이면 ~/pinky_loop_memory/camera_calibration.json 에 저장합니다.

사용:  python3 tools/camera_calibrate.py [--cols 9 --rows 6 --square 0.025]
"""
import argparse, os, sys, json, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
import numpy as np, cv2
from pinky_loop_racer import frame_sources

ap = argparse.ArgumentParser(); ap.add_argument('--cols', type=int, default=9); ap.add_argument('--rows', type=int, default=6)
ap.add_argument('--square', type=float, default=.025); ap.add_argument('--device', default='auto')
ap.add_argument('--width', type=int, default=640); ap.add_argument('--height', type=int, default=480); ap.add_argument('--views', type=int, default=20)
a = ap.parse_args()
src, errors = frame_sources.open_first(a.device, a.width, a.height)
if src is None: sys.exit('카메라를 열 수 없습니다: ' + str(errors))
obj = np.zeros((a.rows * a.cols, 3), np.float32); obj[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
objs, imgs, last = [], [], 0.
print(f'체커보드를 보여 주세요. {a.views}장 필요 (Ctrl+C 중단)')
try:
    while len(imgs) < a.views:
        rgb = src.read()
        if rgb is None or time.time() - last < .7: continue
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        ok, c = cv2.findChessboardCorners(gray, (a.cols, a.rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok: continue
        c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, .01))
        objs.append(obj); imgs.append(c); last = time.time(); print(f'  {len(imgs)}/{a.views}')
finally:
    src.close()
h, w = gray.shape
rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, (w, h), None, None)
path = os.path.expanduser('~/pinky_loop_memory/camera_calibration.json'); os.makedirs(os.path.dirname(path), exist_ok=True)
json.dump(dict(width=w, height=h, K=K.tolist(), dist=dist.ravel().tolist(), rms=rms), open(path, 'w'), indent=2)
print(f'저장: {path}  (재투영 오차 {rms:.2f}px, 1px 안팎이면 양호)')
