#!/usr/bin/env python3
"""DRS 검출선·구간·경기선·추월선을 지도 위에 표시 (확인/현장 표시용).
  python3 scripts/draw_drs.py data/maps/track_wide_20261126_v1_drs [out.png]"""
import json, math, sys
from pathlib import Path
import numpy as np, yaml
from PIL import Image, ImageDraw, ImageFont

md = Path(sys.argv[1]); out = Path(sys.argv[2]) if len(sys.argv) > 2 else md / 'drs_preview.png'
m = yaml.safe_load(open(md / 'map.yaml')); img = np.array(Image.open(md / m['image']))[::-1]; res = m['resolution']; org = m['origin']
d = json.load(open(md / 'path.json')); C = np.array(d['lanes']['center']); n = len(C)
main = np.array(d['lanes']['main']); lane = np.array(d['lanes']['pass']); za, zb = d['drs']['zone']; det = d['drs']['detect_idx']
S = 6; H, W = img.shape
base = np.stack([img[::-1]] * 3, -1).astype(np.uint8); base[img[::-1] == 254] = (255, 255, 255)
im = Image.fromarray(base).resize((W * S, H * S), Image.NEAREST).convert('RGB'); dr = ImageDraw.Draw(im)
try:
    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 18, index=1)
except OSError:
    font = ImageFont.load_default()
px = lambda x, y: ((x - org[0]) / res * S, (H - (y - org[1]) / res) * S)
nrm = lambda i: np.array([-math.sin(C[i % n, 2]), math.cos(C[i % n, 2])])
def lanept(off, i): return C[i % n, :2] + off[i % n] * nrm(i)
s = np.r_[0, np.cumsum(np.hypot(*np.diff(C[:, :2], axis=0).T))]
# DRS 구간 음영
for i in range(za, zb + 1):
    for f in np.linspace(-0.26, 0.26, 14):
        x, y = C[i % n, :2] + f * nrm(i); X, Y = px(x, y)
        if img[int((y - org[1]) / res), int((x - org[0]) / res)] == 254:
            dr.ellipse([X - 4, Y - 4, X + 4, Y + 4], fill=(200, 230, 255))
# 선들
for off, col, wd in ((np.zeros(n), (170, 170, 170), 2), (main, (0, 150, 0), 4)):
    dr.line([px(*lanept(off, i)) for i in range(n + 1)], fill=col, width=wd)
dr.line([px(*lanept(lane, i)) for i in range(za, zb + 1)], fill=(220, 0, 0), width=4)
def cross(i, col, label, dy=0, dx=6):
    a = C[i % n, :2] + 0.3 * nrm(i); b = C[i % n, :2] - 0.3 * nrm(i); dr.line([px(*a), px(*b)], fill=col, width=5)
    X, Y = px(*a); tw = dr.textlength(label, font=font); X = min(X + dx, im.width - tw - 6)
    dr.rectangle([X - 2, Y - 26 + dy, X + tw + 2, Y - 2 + dy], fill=(255, 255, 255)); dr.text((X, Y - 24 + dy), label, fill=col, font=font)
cross(det, (230, 120, 0), f'DRS 검출선 (출발점 {abs(det) * 0.05:.2f} m 전)', 70, -40)
cross(za, (0, 90, 220), 'DRS 구간 시작', -6, 10)
cross(zb, (0, 90, 220), f'DRS 구간 끝 (출발점 {s[zb % n]:.2f} m 후)')
X, Y = px(*C[0, :2]); dr.ellipse([X - 9, Y - 9, X + 9, Y + 9], fill=(0, 200, 0), outline=(0, 0, 0))
dr.text((X - 30, Y + 12), '출발점', fill=(0, 120, 0), font=font)
# 진행 방향 화살표
i = 12; a, b = C[i, :2], C[i + 4, :2]; A, B = px(*a), px(*b); dr.line([A, B], fill=(0, 0, 0), width=3)
ang = math.atan2(B[1] - A[1], B[0] - A[0]); dr.polygon([B, (B[0] - 14 * math.cos(ang - .4), B[1] - 14 * math.sin(ang - .4)),
                                                       (B[0] - 14 * math.cos(ang + .4), B[1] - 14 * math.sin(ang + .4))], fill=(0, 0, 0))
leg = ['진행 방향: 화살표', '초록 = 경기선 (평소 주행, 안쪽 벽 쪽)', '빨강 = 추월선 (DRS 구간에서 뒤차만, 바깥 벽 쪽)',
       '하늘색 = DRS 구간', '회색 = 지도 중앙선']
canvas = Image.new('RGB', (im.width, im.height + 24 * len(leg) + 16), (255, 255, 255)); canvas.paste(im, (0, 0))
cd = ImageDraw.Draw(canvas)
for k, t in enumerate(leg):
    cd.text((12, im.height + 8 + 24 * k), t, fill=(0, 0, 0), font=font)
canvas.save(out); print(out)
