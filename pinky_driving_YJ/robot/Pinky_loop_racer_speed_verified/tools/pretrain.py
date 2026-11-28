#!/usr/bin/env python3
"""맵(pgm+yaml)으로 시뮬레이션에서 미리 학습해 실기용 reference.json을 만듭니다.

실기에 그대로 쓰지 않는 것:
  * 랩타임 기준: 시뮬레이션은 실제보다 빨라서 실기 랩이 영영 못 이깁니다 → 비워 둠(999 s).
    실기 첫 깨끗한 랩이 기준이 되고, 학습된 속도 상한은 그 랩으로 옮겨집니다.
  * 속도 상한: --cap-scale(기본 0.8)배로 낮춤. 실기 --max-speed보다 높으면 실행 시 그 값으로 제한.
좌표는 맵 좌표(m). 마커 위치가 실제와 다르면 학습 경로가 어긋나니 정확히 넣으세요.

예) python3 tools/pretrain.py --map ~/map.yaml --start 0 0 0 --marker0 0.40 0.145 --marker1 0.40 -0.14 \\
        --laps 25 --out ~/pinky_loop_memory/integrated/reference.json
"""
import argparse, json, math, os, sys, tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / 'validation'))
for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS'): os.environ.setdefault(k, '1')
import marker_loop_test as M


def export(reference, cap_scale):
    d = json.loads(json.dumps(reference))
    d['caps'] = [max(.05, round(c * cap_scale, 4)) for c in d['caps']]
    d['source'] = 'simulation'; d['simulated_seconds'] = d['seconds']; d['seconds'] = 999.
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True); ap.add_argument('--start', type=float, nargs=3, required=True, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--marker0', type=float, nargs=2, required=True); ap.add_argument('--marker1', type=float, nargs=2, required=True)
    ap.add_argument('--laps', type=int, default=25); ap.add_argument('--max-speed', type=float, default=.25)
    ap.add_argument('--seed', type=int, default=3); ap.add_argument('--cap-scale', type=float, default=.8)
    ap.add_argument('--no-line-learning', action='store_true'); ap.add_argument('--out', required=True)
    a = ap.parse_args()
    start = (a.start[0], a.start[1], math.radians(a.start[2]))
    M.add_map_track('user_map', str(Path(a.map).expanduser()), start, {0: tuple(a.marker0), 1: tuple(a.marker1)})
    with tempfile.TemporaryDirectory() as mem:
        r = M.run('user_map', a.laps, not a.no_line_learning, seed=a.seed, max_speed=a.max_speed,
                  max_steps=40 * 600 + a.laps * 1200, memory_dir=mem)
    print('시뮬레이션 랩타임:', r['lap_times'])
    print('충돌:', r['collision'], '/ 놓친 랩:', [e for e in r['events'] if 'reset' in e])
    if r['collision'] or r['reference'] is None:
        sys.exit('학습 실패: 충돌했거나 기준 랩이 없습니다. 맵/마커/출발 위치를 확인하세요.')
    out = Path(a.out).expanduser(); out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(export(r['reference'], a.cap_scale)))
    print(f'저장: {out}  (최고 시뮬레이션 랩 {r["reference"]["seconds"]:.1f} s, 실기용으로 기준 시간은 비워 둠)')


if __name__ == '__main__':
    main()
