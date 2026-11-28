"""Multi-lap closed loop: real planner/recovery/MarkerGate/MarkerLapObserver/Experience.

Simulated parts: lidar (ray-cast), floor-marker sightings (camera cone + range +
noise + latency, no image rendering here; image detection is covered by
tests/test_markers.py) and wheel odometry with drift. Not hardware qualification.
"""
import sys, json, math, argparse, tempfile, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from simulate import World
from complex_track import CurvedWorld
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation, rollout
from pinky_loop_racer.planning import Planner, slew
from pinky_loop_racer.recovery import PivotRecovery
from pinky_loop_racer.gate import MarkerGate
from pinky_loop_racer.lap_observer import MarkerLapObserver
from pinky_loop_racer.experience import Experience, LineExperience
from pinky_loop_racer.geometry import advance, relative, transform, compose, wrap

TRACKS = {
    # square loop, 30 cm lane (validation/loop_test.py); gate across the first straight
    'square30': dict(world=lambda: World([(-.15, -.15, 1.15, .15), (.85, -1.15, 1.15, .15), (-.15, -1.15, 1.15, -.85), (-.15, -1.15, .15, .15)]),
                     start=(.20, 0., 0.), markers={0: (.55, .14), 1: (.55, -.14)}),
    # square loop, 40 cm lane: room for a better line
    'square40': dict(world=lambda: World([(-.20, -.20, 1.40, .20), (1.00, -1.40, 1.40, .20), (-.20, -1.40, 1.40, -1.00), (-.20, -1.40, .20, .20)]),
                     start=(.25, 0., 0.), markers={0: (.65, .19), 1: (.65, -.19)}),
    # photo-inspired bends (validation/complex_track.py), 35 cm lane
    'bends35': dict(world=lambda: CurvedWorld(.35), start=(1.0, .25, 0.), markers={0: (1.35, .25 + .165), 1: (1.35, .25 - .165)}),
}

class Odometry:
    """Integrates true motion with a scale error and a heading bias (drift)."""
    def __init__(self, pose, scale=1.01, yaw_bias=math.radians(.6)):
        self.est = np.array(pose, float); self.prev = np.array(pose, float); self.scale = scale; self.bias = yaw_bias
    def step(self, true_pose):
        d = relative(true_pose, self.prev); dist = math.hypot(d[0], d[1])
        d2 = np.array([d[0] * self.scale, d[1] * self.scale, d[2] + self.bias * dist])
        self.est = compose(self.est, d2); self.prev = np.array(true_pose, float); return self.est.copy()

class _keep:
    def __init__(self, path): self.path = path
    def __enter__(self): return self.path
    def __exit__(self, *a): return False

def true_gate_yaw(odo, T):
    """Where the true gate direction (world +x for these tracks) appears in the drifted odom frame."""
    w2o = compose(odo.est, relative([0, 0, 0], odo.prev))     # world -> odom transform as a pose
    return wrap(w2o[2] + 0.)

def camera_sightings(true_pose, markers, cfg, rng, hfov=62., near=.25, far=.65, noise=.015):
    out = []
    for mid, xy in markers.items():
        b = relative(np.array([xy[0], xy[1], 0.]), true_pose)[:2] - [cfg.camera_x, 0]
        r = math.hypot(*b); bearing = math.atan2(b[1], b[0])
        if near < r < far and abs(bearing) < math.radians(hfov / 2):
            out.append((mid, b + [cfg.camera_x, 0] + rng.normal(0, noise, 2)))
    return out

def add_map_track(name, yaml_path, start, markers):
    """Register a track from a ROS map (pgm+yaml): start=(x,y,yaw), markers={id:(x,y)} in map coordinates."""
    from map_world import MapWorld
    TRACKS[name] = dict(world=lambda: MapWorld(yaml_path, start[:2]), start=tuple(start), markers=dict(markers))

def run(track, laps, line_learning, seed=3, max_speed=.25, drift=True, max_steps=6000, hide=(), memory_dir=None,
        start_jitter=None, odom_drift=None, **overrides):
    T = dict(TRACKS[track]); T['markers'] = {k: v for k, v in T['markers'].items() if k not in hide}; world = T['world']()
    if start_jitter is not None: T['start'] = tuple(np.array(T['start']) + np.asarray(start_jitter))
    with (tempfile.TemporaryDirectory() if memory_dir is None else _keep(memory_dir)) as folder:
        cfg = Config(**{**dict(memory_dir=folder, lap_source='marker', line_learning=line_learning, max_speed=max_speed), **overrides})
        planner = Planner(cfg); recovery = PivotRecovery(cfg); gate = MarkerGate(cfg)
        memory = MarkerLapObserver(cfg); exp = (LineExperience if line_learning else Experience)(cfg)
        first_loaded = exp.data is not None; rng = np.random.default_rng(seed)
        pose = np.array(T['start'], float)
        odo = Odometry(pose, *(odom_drift if odom_drift is not None else ((1.01, math.radians(.6)) if drift else (1., 0.))))
        cmd = (0., 0.); history = []; events = []; collision = False; times = []; min_clear = 5.; reasons = {}
        for i in range(max_steps):
            now = i * .1; odom = odo.step(pose); history.append(odom.copy())
            if i >= 1:   # camera frame from 0.1 s ago
                for mid, base in camera_sightings(true_hist, T['markers'], cfg, rng):
                    gate.observe(mid, base, history[-2], now)
            true_hist = pose.copy()
            obs = Observation(world.scan(pose, cfg, rng), cfg, cmd, age=.05); fp = obs.fingerprint(72)
            t0 = time.perf_counter()
            guide, cap, matched = exp.target(odom, fp, i)
            weight = cfg.line_weight if (matched and cfg.line_learning) else .2
            plan = planner.plan(obs, cmd, cap if matched else cfg.first_lap_speed, guide, weight)
            plan = recovery.apply(plan, obs, cmd, odom, now, lap=memory.first, scan=fp)
            times.append((time.perf_counter() - t0) * 1000)
            if plan.reason != 'DRIVE': exp.interrupt(plan.reason)
            reasons[plan.reason] = reasons.get(plan.reason, 0) + 1
            event = memory.update(odom, fp, None, now, cmd[0], plan.clearance, plan.reason, False, i,
                                  gate=gate.pose(), gate_half_width=gate.half_width, lateral=obs.lateral_free())
            if event:
                if event['event'] == 'LAP_COMPLETE':
                    corrected = gate.relocalize(obs.hits, odom)
                    if corrected is not None: memory.reanchor(corrected)
                    exp.accept(memory.last)
                    if exp.line_job is not None: exp.line_job.join()   # sim: no real-time thread race
                    events.append(dict(lap=event['lap'], seconds=round(event['seconds'], 2), length=round(event['length_m'], 3),
                                       accepted=exp.event == 'REFERENCE_ACCEPTED', eval=exp.lap_evaluation, ref_seconds=round(exp.data['seconds'], 2) if exp.data else None,
                                       line=exp.line_info.get('max_shift_m'), line_scale=exp.line_scale, icp=gate.last_icp,
                                       gate_yaw_err_deg=round(math.degrees(wrap(gate.yaw - true_gate_yaw(odo, T))), 2)))
                elif event['event'] == 'LAP_START': exp.start(); gate.lock(); gate.remember_scan(obs.hits, odom)
                else: exp.interrupt('PARTIAL_LAP_RESET'); events.append(dict(reset=event.get('reason')))
                if memory.started is not None: exp.align_to(memory.anchor)
            for _ in range(4):
                cmd = slew(cmd, (plan.v, plan.w), .025, cfg) if (plan.v, plan.w) != (0, 0) else (0., 0.)
                if not obs.check(rollout(*cmd, cfg, .12, horizon=.12))[0]: cmd = (0., 0.)
                pose = advance(pose, *cmd, .025)
                if world.collision(pose, cfg): collision = True; break
            min_clear = min(min_clear, plan.clearance if plan.reason == 'DRIVE' else 5.)
            if collision or memory.laps >= laps: break
        final_reference = None if exp.data is None else json.loads(json.dumps(exp.data))
        exp.close()
    lap_times = [e['seconds'] for e in events if 'lap' in e]
    return dict(track=track, line_learning=line_learning, drift=drift, collision=collision, laps=memory.laps,
                lap_times=lap_times, best=min(lap_times) if lap_times else None, events=events,
                gate=gate.status(), compute_ms_p95=round(float(np.percentile(times, 95)), 1), reasons=reasons,
                reference=final_reference, initial_reference_loaded=bool(first_loaded))

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--track', default='square40'); ap.add_argument('--laps', type=int, default=12)
    ap.add_argument('--no-line', action='store_true'); ap.add_argument('--no-drift', action='store_true')
    ap.add_argument('--seed', type=int, default=3); ap.add_argument('--output', default='')
    a = ap.parse_args()
    r = run(a.track, a.laps, not a.no_line, a.seed, drift=not a.no_drift)
    if a.output: Path(a.output).write_text(json.dumps(r, indent=2))
    print(json.dumps({k: v for k, v in r.items() if k != 'events'}))
    for e in r['events']: print(' ', e)
