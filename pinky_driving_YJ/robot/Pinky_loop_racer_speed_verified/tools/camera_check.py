#!/usr/bin/env python3
"""카메라 점검 + 아루코 인식 확인 (ROS 불필요, 레이서는 꺼 둔 상태에서 실행).

1) picamera2 / GStreamer libcamerasrc / V4L2 장치를 차례로 열어 보고 결과를 출력
2) 열린 카메라로 몇 초간 프레임을 받아 마커(DICT_4X4_50, ID 0/1)를 찾음
3) 로봇 시점 사진을 저장: ~/pinky_loop_memory/camera_view.jpg (원본),
                        ~/pinky_loop_memory/camera_markers.jpg (인식 표시)

사용:  cd ~/Pinky_loop_racer_speed_verified && python3 tools/camera_check.py [--seconds 5] [--device auto]
"""
import argparse, os, sys, time, math
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
from pinky_loop_racer.config import Config
from pinky_loop_racer import frame_sources

ap = argparse.ArgumentParser(); ap.add_argument('--seconds', type=float, default=5.)
ap.add_argument('--device', default='auto'); ap.add_argument('--width', type=int, default=640); ap.add_argument('--height', type=int, default=480)
ap.add_argument('--rotation', default='auto', choices=('auto', '0', '180'), help='180: 카메라가 거꾸로 달린 경우')
ap.add_argument('--camera-height', type=float, default=0., help='렌즈 중심의 바닥 높이 [m], 자로 잰 값 (0=자동)')
ap.add_argument('--hfov', type=float, default=62., help='수평 화각 [deg]. OV5647(파이 카메라 v1)은 53.5')
a = ap.parse_args()
cfg = Config(camera_device=a.device, camera_width=a.width, camera_height=a.height, camera_rotation=a.rotation,
             camera_mount_height=a.camera_height, camera_hfov_deg=a.hfov)
out_dir = os.path.expanduser('~/pinky_loop_memory'); os.makedirs(out_dir, exist_ok=True)

print('== 1. 카메라 열기 ==')
src, errors = frame_sources.open_first(a.device, a.width, a.height)
for label, err in errors: print(f'  실패  {label:<28} {err}')
if src is None:
    print('\n카메라를 하나도 열지 못했습니다. 위 실패 이유를 그대로 보내 주세요.')
    print('참고: 라즈베리파이 카메라(CSI)는 보통 picamera2가 필요합니다 →  python3 -c "import picamera2"')
    sys.exit(1)
print(f'  성공  {src.name}')

try:
    import cv2
    from pinky_loop_racer.markers import MarkerEstimator
    est = MarkerEstimator(cfg)
except Exception as exc:
    est = None; print('마커 검출기 사용 불가:', exc)

print(f'\n== 2. {a.seconds:.0f}초 동안 프레임 받기 / 마커 찾기 ==')
t0 = time.time(); frames = 0; seen = {}; last = None; result = None
while time.time() - t0 < a.seconds:
    img = src.read()
    if img is None: continue
    frames += 1; last = img
    if est is not None:
        result = est.process(img)
        for m in result['markers']: seen.setdefault(m['id'], []).append(m)
src.close()
fps = frames / max(1e-6, time.time() - t0)
print(f'  프레임 {frames}장, {fps:.1f} fps, 해상도 {last.shape[1]}x{last.shape[0]}' if last is not None else '  프레임 없음')
if last is None: sys.exit(1)

import cv2
rot = result.get('rotation') if result else None
upright = (lambda im: im[::-1, ::-1].copy()) if rot == 180 else (lambda im: im)
cv2.imwrite(os.path.join(out_dir, 'camera_view.jpg'), upright(last[:, :, ::-1]))
for mid in (cfg.marker_id_a, cfg.marker_id_b):
    s = seen.get(mid, [])
    if not s: print(f'  ID {mid}: 못 찾음'); continue
    rate = 100 * len(s) / frames; m = s[-1]
    pos = f", 바닥 위치 앞 {m['base'][0]:.2f} m / 왼쪽 {m['base'][1]:+.2f} m, 추정 크기 {m['side_m']*100:.1f} cm" if 'base' in m else ''
    print(f'  ID {mid}: {rate:.0f}% 프레임에서 인식, 화면 크기 {m["side_px"]:.0f}px{pos}')
if result is not None:
    votes = result.get('rotation_votes', {})
    print('  카메라 방향:', {0: '정방향', 180: '180도 뒤집힘 (자동 보정됨)', None: '아직 판정 안 됨'}[rot], f'(판정표 {votes})')
    print('  카메라 장착 추정:', result['mount'] if result['mount_ready'] else '아직 없음 (마커를 0.3~0.6 m 앞에 두고 다시 실행)',
          '/ 내부 파라미터:', result['intrinsics'])

annot = upright(last).copy()      # detect on the upright view so the drawn labels read correctly
if est is not None:
    gray = cv2.cvtColor(annot, cv2.COLOR_RGB2GRAY); corners, ids, _ = est._detect(gray)
    annot = annot[:, :, ::-1].copy()
    if ids is not None: cv2.aruco.drawDetectedMarkers(annot, corners, ids)
else: annot = annot[:, :, ::-1].copy()
cv2.imwrite(os.path.join(out_dir, 'camera_markers.jpg'), annot)
both = all(seen.get(m) for m in (cfg.marker_id_a, cfg.marker_id_b))
if not both:
    print('\n※ 두 마커가 한 화면에 같이 잡혀야 처음 게이트가 만들어집니다.')
    print('   로봇을 게이트 정면 가운데에서 0.5~0.6 m 정도 뒤로 물려 놓고 다시 실행해 보세요.')
print(f'\n사진 저장: {out_dir}/camera_view.jpg, {out_dir}/camera_markers.jpg')
print('마커 크기가 6.0 cm에서 1 cm 이상 다르면 카메라 보정(tools/camera_calibrate.py)을 권합니다.')
