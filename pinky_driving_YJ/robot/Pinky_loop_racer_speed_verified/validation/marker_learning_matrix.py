"""Lap-time learning matrix for validation/MARKER_LEARNING_REPORT_ko.md (simulation only)."""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.path.insert(0, str(Path(__file__).resolve().parent))
import marker_loop_test as M
track, mode, seed = sys.argv[1], sys.argv[2], int(sys.argv[3])
kw = dict(line_step=0.) if mode == 'speed_only' else {}
r = M.run(track, 12, True, seed=seed, max_steps=9000, **kw)
br = sum(v for k, v in r['reasons'].items() if k.startswith('BRAKING'))
out = dict(track=track, mode=mode, seed=seed, laps=r['lap_times'], best=r['best'], collision=r['collision'], braking_ticks=br,
           accepted=[e['lap'] for e in r['events'] if e.get('accepted')], resets=[e for e in r['events'] if 'reset' in e],
           gate=r['gate'], compute_ms_p95=r['compute_ms_p95'],
           gate_yaw_err_deg=[e.get('gate_yaw_err_deg') for e in r['events'] if 'lap' in e])
print(json.dumps(out))
