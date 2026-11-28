#!/usr/bin/env python3
"""S03: 매핑 주행 bag → 루프 보정 지도 + 중심선 폐곡선 경로 + 여유 검사 + manifest.

예) source /opt/ros/jazzy/setup.bash
    python3 scripts/build_track.py ~/pinky_ws/bags/lap2_192049 --map-id track_a_20261125_v1

출력: data/maps/<map_id>/{map.pgm,map.yaml,path.csv,path.json,preview.png,report.json,manifest.json}
지도 frame = bag의 odom frame (첫 자세가 원점). AMCL 등에서 이 지도를 'map' frame으로 쓴다.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
for pkg in (ROOT / 'src').glob('pinky_gp_*'):
    sys.path.insert(0, str(pkg))
from pinky_gp_navigation import track_builder as tb  # noqa: E402
from pinky_gp_recon.map_finalize import manifest  # noqa: E402


def read_bag(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri)), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/odom', '/scan']))
    odom, scans = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/odom':
            m = deserialize_message(data, Odometry); q = m.pose.pose.orientation
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                         m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
        else:
            m = deserialize_message(data, LaserScan)
            a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
            scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a, np.asarray(m.ranges, float)))
    return np.array(odom), scans


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--map-id', required=True)
    ap.add_argument('--res', type=float, default=0.02)
    ap.add_argument('--max-range', type=float, default=2.0)
    ap.add_argument('--lidar-x', type=float, default=-0.017, help='base_footprint 기준 (S00 TF)')
    ap.add_argument('--lidar-yaw-deg', type=float, default=180.0, help='S00 TF: 180°')
    ap.add_argument('--robot-radius', type=float, default=0.085, help='nav2 footprint 0.12x0.12 외접원')
    ap.add_argument('--margin', type=float, default=0.03)
    ap.add_argument('--overlap', type=float, default=0.9, help='루프 보정 ICP에 쓸 겹침 길이 [m]')
    ap.add_argument('--first-within', type=float, default=0.3, help='여러 바퀴 bag: 출발점 이 거리 안 첫 복귀를 1바퀴로 (m)')
    ap.add_argument('--out', default=str(ROOT / 'data' / 'maps'))
    a = ap.parse_args()
    out = Path(a.out) / a.map_id
    out.mkdir(parents=True, exist_ok=True)
    rep = {'bag': str(Path(a.bag).resolve()), 'map_id': a.map_id, 'params': vars(a)}

    odom, scans = read_bag(a.bag)
    odom[:, 3] = np.unwrap(odom[:, 3])
    st = np.array([s[0] for s in scans])
    keep = (st >= odom[0, 0]) & (st <= odom[-1, 0])
    scans = [s for s, k in zip(scans, keep) if k]; st = st[keep]
    poses = np.c_[[np.interp(st, odom[:, 0], odom[:, i]) for i in (1, 2, 3)]].T
    s = tb.path_length(poses[:, :2])
    lidar = dict(lidar_xy=(a.lidar_x, 0.), lidar_yaw=math.radians(a.lidar_yaw_deg), max_range=a.max_range)

    # 1. 루프 보정
    k, s_close, gap = tb.find_loop_closure(poses[:, :2], first_within=a.first_within)
    pts = lambda sel: np.vstack([tb.scan_points(poses[i], scans[i][1], scans[i][2], **lidar)[0] for i in np.where(sel)[0]])
    dst = pts(s <= a.overlap)
    src = pts((s >= s_close) & (s <= s_close + a.overlap))
    dx, dy, dth, rms, frac = tb.icp_2d(src, dst)
    rep['loop'] = {'path_total_m': float(s[-1]), 'closure_s_m': s_close, 'closure_gap_m': gap,
                   'icp': {'dx': dx, 'dy': dy, 'dth_deg': math.degrees(dth), 'rms_m': rms, 'inlier': frac}}
    if abs(dth) > math.radians(15) or math.hypot(dx, dy) > 0.3 or frac < 0.5:
        raise SystemExit(f'loop correction rejected: {rep["loop"]}')
    corr = tb.apply_loop_correction(poses, s, s_close, (dx, dy, dth))

    # 2. 지도 + 정리
    use = np.where(s <= s_close + a.overlap)[0][::2]    # 첫 바퀴(+겹침)만: 이후 바퀴는 루프 보정 밖이라 drift
    rep['map_scans'] = {'used': int(len(use)), 'total': len(scans), 'laps_in_bag': round(float(s[-1] / s_close), 2)}
    scan_hits = [tb.scan_points(corr[i], scans[i][1], scans[i][2], **lidar) for i in use]
    img, origin = tb.build_grid(scan_hits, res=a.res)
    img = tb.clean_track(img, corr[:, :2], origin, a.res)
    clear = tb.clearance_map(img, a.res)

    # 3. 중심선 (한 바퀴 구간)
    lap = corr[s <= s_close, :2]
    required = a.robot_radius + a.margin
    path = tb.center_path(img, origin, a.res, lap)
    path = tb.push_from_walls(path, clear, origin, a.res, target=required + 0.02)
    yaw, kappa = tb.headings_and_curvature(path)
    ok, cmin, cmin_xy, bad = tb.check_clearance(path, clear, origin, a.res, required)
    cl_pts = clear[tuple(tb.world_to_grid(path, origin, a.res).T)]
    rep['path'] = {'points': len(path), 'length_m': float(tb.path_length(np.vstack([path, path[:1]]))[-1]),
                   'max_curvature': float(np.abs(kappa).max()), 'min_turn_radius_m': float(1 / np.abs(kappa).max()),
                   'clearance': {'required_m': required, 'min_m': cmin, 'min_at': cmin_xy.tolist(),
                                 'below_fraction': bad, 'passed': ok,
                                 'vertex_p05_m': float(np.percentile(cl_pts, 5))}}

    # 저장
    Image.fromarray(img[::-1]).save(out / 'map.pgm')
    (out / 'map.yaml').write_text(yaml.safe_dump({
        'image': 'map.pgm', 'mode': 'trinary', 'resolution': a.res, 'origin': [origin[0], origin[1], 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, sort_keys=False))
    with open(out / 'path.csv', 'w') as f:
        f.write('x,y,yaw,curvature,clearance\n')
        for (x, y), w, kk, c in zip(path, yaw, kappa, cl_pts):
            f.write(f'{x:.4f},{y:.4f},{w:.4f},{kk:.4f},{c:.3f}\n')
    (out / 'path.json').write_text(json.dumps({
        'frame_id': 'map', 'closed': True, 'map_id': a.map_id, 'direction': 'as driven in bag',
        'points': [[round(float(x), 4), round(float(y), 4), round(float(w), 4)] for (x, y), w in zip(path, yaw)]}))
    (out / 'report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False, default=str))
    if ok:
        (out / 'manifest.json').write_text(json.dumps(
            manifest(out / 'map.yaml', out / 'map.pgm', out / 'path.json', geometry_checked=True), indent=2))

    # 미리보기
    S = 4; H, W = img.shape
    im = Image.fromarray(img[::-1]).convert('RGB').resize((W * S, H * S), Image.NEAREST)
    d = ImageDraw.Draw(im)
    g = lambda p: ((p[0] - origin[0]) / a.res * S, (H - (p[1] - origin[1]) / a.res) * S)
    d.line([g(p) for p in poses[:, :2]], fill=(255, 170, 170), width=1)
    d.line([g(p) for p in np.vstack([path, path[:1]])], fill=(0, 90, 255), width=3)
    for p, c in zip(path, cl_pts):
        if c < required:
            x, y = g(p); d.ellipse([x - 4, y - 4, x + 4, y + 4], outline='red', width=2)
    x, y = g(path[0]); d.ellipse([x - 6, y - 6, x + 6, y + 6], fill='green')
    x2, y2 = g(path[3]); d.line([(x, y), (x2, y2)], fill='green', width=3)
    d.text((4, 4), f'{a.map_id}  path {rep["path"]["length_m"]:.2f} m  min clearance {cmin:.3f} m '
                   f'(req {required:.3f}) {"PASS" if ok else "FAIL"}', fill='red')
    im.save(out / 'preview.png')
    print(json.dumps({'loop': rep['loop'], 'path': rep['path']}, indent=1, default=str))
    print('saved ->', out)
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
