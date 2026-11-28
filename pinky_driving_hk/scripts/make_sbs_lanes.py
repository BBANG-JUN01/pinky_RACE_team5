#!/usr/bin/env python3
"""S09 나란히(side-by-side) 차선: 공격(atk)·수비(def) 차선을 각 벽에 바짝 붙여 만든다 (코너 포함).

  python3 scripts/make_sbs_lanes.py data/maps/track_wide_20261126_v1_drs data/maps/track_wide_20261126_v1_sbs \
      --region 137 69 --wall 0.035 --decide 62

- 입력 path.json(lanes center/main/pass) 을 그대로 두고 lanes.atk / lanes.def 추가 (중심선 normal 기준 횡오프셋, 좌측 +).
- region [a, b] (출발선 걸치면 b < a, 펼쳐서 처리) 안에서 atk = 좌측 벽 hug, def = 우측 벽 hug, 양 끝 taper 로 main 복귀.
  hug = 벽까지 거리(통로 normal 광선) - (반폭 0.06 + wall). 코너 안쪽은 곡률 반경의 0.6 배 이하로 제한(경로 접힘 방지).
- 진짜 여유(거리 변환) 검사: 몸체 4 모서리 중 최소가 wall - 0.005 미만이면 해당 점 오프셋을 중심 쪽으로 당김 (반복).
- 두 차선 중심 간격 - 0.12 = 로봇 간 빈 간격. 리포트에 최소값·위치.
- sbs: {region, decide, attack_window} 를 path.json 에 기록 (coordinator 가 사용).
"""
import argparse, json, math, shutil
from pathlib import Path
import numpy as np, yaml
from PIL import Image
from scipy import ndimage

ap = argparse.ArgumentParser()
ap.add_argument('src'); ap.add_argument('dst')
ap.add_argument('--region', type=int, nargs=2, default=[137, 69])
ap.add_argument('--wall', type=float, default=0.035, help='몸체 가장자리 ~ 벽 목표 여유 (m)')
ap.add_argument('--taper', type=int, default=6)
ap.add_argument('--kmax', type=float, default=18.0, help='차선 곡률 상한 (중심선 최대 14)')
ap.add_argument('--decide', type=int, default=62, help='이 idx 까지 못 앞서면 공격 취소 (region 끝 전)')
ap.add_argument('--attack-end', type=int, default=55, help='공격 시작 허용 마지막 idx')
a = ap.parse_args()
src, dst = Path(a.src), Path(a.dst); dst.mkdir(parents=True, exist_ok=True)
m = yaml.safe_load(open(src / 'map.yaml'))
if src.resolve() != dst.resolve():
    shutil.copy(src / 'map.yaml', dst / 'map.yaml'); shutil.copy(src / m['image'], dst / m['image'])
img = np.array(Image.open(src / m['image']))[::-1]; res, org = m['resolution'], m['origin']
D = ndimage.distance_transform_edt(img == 254) * res
d = json.load(open(src / 'path.json')); L = d['lanes']; C = np.array(L['center']); n = len(C)
main = np.array(L['main'])
nrm = np.c_[-np.sin(C[:, 2]), np.cos(C[:, 2])]


def ray(x, y, ang):
    for s in np.arange(0, 0.6, 0.005):
        i = int((y + s * math.sin(ang) - org[1]) / res); j = int((x + s * math.cos(ang) - org[0]) / res)
        if img[i, j] != 254:
            return s
    return 0.6


dl = np.array([ray(x, y, w + math.pi / 2) for x, y, w in C]); dr = np.array([ray(x, y, w - math.pi / 2) for x, y, w in C])
yaw = np.unwrap(C[:, 2]); k = np.gradient(yaw) / 0.05
ks = np.convolve(np.r_[k[-3:], k, k[:3]], np.ones(7) / 7, 'same')[3:-3]
half = 0.06 + a.wall


def smooth(v, w=5):
    pad = np.r_[v[-w:], v, v[:w]]; return np.convolve(pad, np.ones(w) / w, 'same')[w:-w]


hugL = smooth(dl - half); hugR = smooth(-(dr - half))
# 코너 안쪽 접힘 방지: 좌회전(k>0) 안쪽 = 좌측(+)
for i in range(n):
    if abs(ks[i]) > 1e-3:
        R = 1 / abs(ks[i])
        if ks[i] > 0:
            hugL[i] = min(hugL[i], 0.6 * R)
        else:
            hugR[i] = max(hugR[i], -0.6 * R)


def corners_clear(off, i):
    c = C[i]; x, y = c[0] + off * nrm[i, 0], c[1] + off * nrm[i, 1]; w = c[2]; best = 9
    for dx, dy in ((0.06, 0.06), (-0.06, 0.06), (-0.06, -0.06), (0.06, -0.06)):
        px = x + dx * math.cos(w) - dy * math.sin(w); py = y + dx * math.sin(w) + dy * math.cos(w)
        best = min(best, D[int((py - org[1]) / res), int((px - org[0]) / res)])
    return best


for it in range(120):   # 실제 여유 보정 (몸체 모서리 기준). 당긴 뒤 이웃과 매끄럽게: 최솟값 보존 smoothing
    bad = 0
    for i in range(n):
        if corners_clear(hugL[i], i) < a.wall:
            hugL[i] -= 0.005; bad += 1
        if corners_clear(hugR[i], i) < a.wall:
            hugR[i] += 0.005; bad += 1
    if not bad:
        break
    if it % 10 == 9:
        hugL = np.minimum(hugL, smooth(hugL, 3)); hugR = np.maximum(hugR, smooth(hugR, 3))
def lane_k(off):
    xy = C[:, :2] + np.asarray(off)[:, None] * nrm; d1 = np.roll(xy, -1, 0) - xy; d0 = xy - np.roll(xy, 1, 0)
    h1, h0 = np.arctan2(d1[:, 1], d1[:, 0]), np.arctan2(d0[:, 1], d0[:, 0])
    return np.abs(np.arctan2(np.sin(h1 - h0), np.cos(h1 - h0))) / np.maximum(1e-3, (np.hypot(*d1.T) + np.hypot(*d0.T)) / 2)


KMAX = a.kmax
for it in range(400):   # 곡률 상한: 초과 점 주변 오프셋을 중심 쪽으로 (벽 여유는 늘어나는 방향이라 안전)
    kL, kR = lane_k(hugL), lane_k(hugR); bad = 0
    for i in np.where(kL > KMAX)[0]:
        for j in range(i - 2, i + 3):
            hugL[j % n] = max(0.0, hugL[j % n] - 0.003)
        bad += 1
    for i in np.where(kR > KMAX)[0]:
        for j in range(i - 2, i + 3):
            hugR[j % n] = min(0.0, hugR[j % n] + 0.003)
        bad += 1
    if not bad:
        break
A_, B_ = a.region
B_u = B_ + n if B_ < A_ else B_
idx = np.arange(A_, B_u + 1)


def ramp(u):
    t = min(u - A_, B_u - u) / a.taper; t = min(1, max(0, t)); return t * t * (3 - 2 * t)


atk = np.array(L['atk']) if 'atk' in L else main.copy(); dfn = np.array(L['def']) if 'def' in L else main.copy()   # 여러 구간: 이전 실행 결과에 누적
for u in idx:
    i = u % n; r = ramp(u)
    atk[i] = main[i] + (hugL[i] - main[i]) * r; dfn[i] = main[i] + (hugR[i] - main[i]) * r
gap = atk - dfn - 0.12
core = [u % n for u in idx if ramp(u) >= 1]   # 이번 구간 core
rep = {'region': [A_, B_], 'wall': a.wall,
       'robot_gap_core_min': round(float(gap[core].min()), 3), 'robot_gap_core_min_idx': int(core[int(np.argmin(gap[core]))]),
       'atk_wall_min': round(min(corners_clear(atk[i], i) for i in core), 3),
       'def_wall_min': round(min(corners_clear(dfn[i], i) for i in core), 3),
       'atk_kmax': round(float(lane_k(atk).max()), 1), 'def_kmax': round(float(lane_k(dfn).max()), 1),
       'gap_lt_0.02_idx': [int(i) for i in core if gap[i] < 0.02]}
out = dict(d); out['map_id'] = dst.name
out['lanes'] = dict(L); out['lanes']['atk'] = atk.round(4).tolist(); out['lanes']['def'] = dfn.round(4).tolist()
zones = [z for z in d.get('sbs_zones', []) if z['region'] != [A_, B_]]
zones.append({'region': [A_, B_], 'decide': a.decide, 'attack_window': [A_ + a.taper, a.attack_end], 'wall': a.wall})
out['sbs_zones'] = zones
json.dump(out, open(dst / 'path.json', 'w')); json.dump(rep, open(dst / 'sbs_report.json', 'w'), indent=1)
print(json.dumps(rep))
# preview
H, W = img.shape; S = 4
rgb = np.stack([img[::-1]] * 3, -1).astype(np.uint8)
im = np.array(Image.fromarray(rgb).resize((W * S, H * S), Image.NEAREST))
for off, col in ((main, (0, 160, 0)), (atk, (220, 0, 0)), (dfn, (0, 0, 220))):
    for i in range(n):
        x, y = C[i, 0] + off[i] * nrm[i, 0], C[i, 1] + off[i] * nrm[i, 1]
        r_, c_ = int((H - (y - org[1]) / res) * S), int((x - org[0]) / res * S)
        im[max(0, r_ - 1):r_ + 2, max(0, c_ - 1):c_ + 2] = col
Image.fromarray(im).save(dst / 'sbs_preview.png')
