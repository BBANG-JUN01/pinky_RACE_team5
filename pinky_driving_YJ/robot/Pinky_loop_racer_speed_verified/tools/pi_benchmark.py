#!/usr/bin/env python3
"""로봇(라즈베리파이)에서 주행 전에 계획 계산 시간을 재는 스크립트. ROS/모터 불필요.

검증용 가상 트랙(validation/simulate.py)에서 node.py의 control()과 같은 계산
(스캔 처리 + 스캔 정합 + 지문 + 계획 + 회복)을 반복하고, 한 주기 시간을 보고합니다.
node.py는 한 주기가 160ms를 넘으면 COMPUTE_OVERRUN으로 정지합니다.

사용:  cd ~/Pinky_loop_racer_speed_verified && OPENBLAS_NUM_THREADS=1 python3 tools/pi_benchmark.py
"""
import os, sys, time, math
for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'): os.environ.setdefault(k, '1')
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'validation'))
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation, rollout
from pinky_loop_racer.planning import Planner, slew
from pinky_loop_racer.recovery import PivotRecovery
from pinky_loop_racer.odometry import LocalOdometry
from pinky_loop_racer.geometry import advance
from simulate import World, scenarios

LIMIT_MS = 160.0

def run(name, width, steps=150):
    cfg = Config(); rects, goal = scenarios(width)[name]
    world = World(rects); planner = Planner(cfg); rec = PivotRecovery(cfg); lo = LocalOdometry()
    pose = np.zeros(3); cmd = (0., 0.); times = []; rng = np.random.default_rng(1)
    for i in range(steps):
        scan = world.scan(pose, cfg, rng)
        t = time.perf_counter()
        obs = Observation(scan, cfg, cmd, age=.05)
        lo.update(pose.copy(), obs.hits)
        obs.fingerprint(); obs.fingerprint(n=72)
        plan = planner.plan(obs, cmd, cfg.max_speed)
        plan = rec.apply(plan, obs, cmd, pose, i * .1, scan=obs.fingerprint(72))
        times.append((time.perf_counter() - t) * 1000)
        for _ in range(4):
            shaped = slew(cmd, (plan.v, plan.w), .025, cfg)
            ok = obs.check(rollout(*shaped, cfg, .12, horizon=.12))[0]
            cmd = shaped if ok else slew(cmd, (0., 0.), .025, cfg)
            pose = advance(pose, *cmd, .025)
        if goal is not None and np.linalg.norm(pose[:2] - goal) < .12: break
    return np.array(times)

if __name__ == '__main__':
    worst = 0.; allt = []
    print(f"{'scenario':<14}{'width':>6}{'p50':>8}{'p95':>8}{'max':>8}  (ms)")
    for width in (.30, .40):
        for name in ('straight', 'left90', 'right_left_S', 'hairpin', 'dead_end'):
            t = run(name, width); allt.append(t); worst = max(worst, t.max())
            print(f"{name:<14}{width:>6.2f}{np.median(t):>8.1f}{np.percentile(t, 95):>8.1f}{t.max():>8.1f}")
    a = np.concatenate(allt)
    print(f"\n전체 p50 {np.median(a):.1f} ms, p95 {np.percentile(a, 95):.1f} ms, 최대 {worst:.1f} ms  (한계 {LIMIT_MS:.0f} ms)")
    if worst < LIMIT_MS * .6: print('판정: 여유 있음. 이 보드에서 계산 시간으로 인한 정지는 나기 어렵습니다.')
    elif worst < LIMIT_MS: print('판정: 한계 안이지만 여유가 적습니다. 다른 프로세스를 줄이고 CPU 클럭/온도를 확인하세요.')
    else: print('판정: 한계 초과. 이 보드/상태에서는 COMPUTE_OVERRUN이 계속 날 수 있습니다.')
