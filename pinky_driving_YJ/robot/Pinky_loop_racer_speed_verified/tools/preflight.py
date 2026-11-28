#!/usr/bin/env python3
"""주행 전 점검 (scripts/start.sh가 자동 실행). 문제마다 원인과 해결 방법을 출력합니다.

  --fix-racers   이전에 실행된 이 레이서 프로세스가 남아 있으면 종료 (기본: start.sh에서 켜짐)
  --kill-foreign /cmd_vel을 보내는 다른 프로그램 후보를 확인 후 종료 (y/N 질문)
종료 코드: 0 = 출발 가능, 1 = 막는 문제 있음, 2 = 점검 자체 실패
"""
import argparse, os, re, signal, subprocess, sys, time
from pathlib import Path

ME = os.getpid()
OK, WARN, FAIL = '  [정상]', '  [주의]', '  [문제]'
problems, warnings = [], []

def say(tag, msg):
    print(f'{tag} {msg}')
    if tag == FAIL: problems.append(msg)
    elif tag == WARN: warnings.append(msg)

def processes():
    out = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or int(p.name) in (ME, os.getppid()): continue
        try: cmd = (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError: continue
        if cmd: out.append((int(p.name), cmd))
    return out

def holders(prefixes):
    """PIDs that have one of the device files open."""
    found = {}
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or int(p.name) == ME: continue
        try:
            for fd in (p / 'fd').iterdir():
                try: target = os.readlink(fd)
                except OSError: continue
                if target.startswith(prefixes): found.setdefault(int(p.name), set()).add(target)
        except OSError: continue
    return found

def stop(pids, label):
    for pid in pids:
        try: os.kill(pid, signal.SIGINT)
        except ProcessLookupError: pass
    deadline = time.time() + 4
    while time.time() < deadline and any(Path(f'/proc/{p}').exists() for p in pids): time.sleep(.2)
    for pid in pids:
        if Path(f'/proc/{pid}').exists():
            try: os.kill(pid, signal.SIGKILL)
            except ProcessLookupError: pass
    left = [p for p in pids if Path(f'/proc/{p}').exists()]
    say(FAIL if left else OK, f'{label} 종료 ' + ('실패: ' + str(left) if left else f'완료 ({len(pids)}개)'))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fix-racers', action='store_true'); ap.add_argument('--kill-foreign', action='store_true')
    ap.add_argument('--seconds', type=float, default=2.5)
    a = ap.parse_args()

    print('== 0. OpenCV / ArUco (마커 랩 판정) ==')
    check_markers()

    print('== 1. 남아 있는 레이서 프로세스 ==')
    racers = [(p, c) for p, c in processes() if 'pinky_loop_racer' in c or re.search(r'\brun\.py\b', c) and 'Pinky_loop' in os.path.realpath(f'/proc/{p}/cwd')]
    if racers:
        for p, c in racers: print(f'      PID {p}: {c[:110]}')
        if a.fix_racers: stop([p for p, _ in racers], '이전 레이서')
        else: say(FAIL, '이전 레이서가 실행 중입니다 → 그 터미널에서 Ctrl+C, 또는 bash scripts/preflight.sh --fix-racers')
    else: say(OK, '없음')

    print('== 2. 카메라 사용 중인 다른 프로그램 ==')
    cam = holders(('/dev/video', '/dev/media'))
    names = dict(processes())
    owner = {p: d for p, d in cam.items() if 'pinky_cam_pub' in names.get(p, '')}
    if owner: say(OK, f'pinky_cam_pub(PID {", ".join(map(str, owner))})이 카메라를 쓰는 중 (정상: 카메라 소유자, 레이서는 토픽 구독)')
    others = {p: d for p, d in cam.items() if 'pinky_loop_racer' not in names.get(p, '') and p not in owner}
    if others:
        for p, d in others.items(): print(f'      PID {p}: {names.get(p, "?")[:90]}  ({", ".join(sorted(d))[:60]})')
        say(WARN, '다른 프로그램이 카메라를 열고 있습니다(카메라 노트북/camera_check 등) → 끄지 않으면 마커를 못 봅니다')
    else: say(OK, '없음')

    print('== 3. ROS (브링업, /cmd_vel) ==')
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
    except ImportError as exc:
        say(FAIL, f'ROS 환경이 없습니다 ({exc}) → source /opt/ros/jazzy/setup.bash; source ~/pinky_pro/install/setup.bash')
        return finish()
    rclpy.init(); node = rclpy.create_node('loop_preflight')
    stamps = {'scan': [], 'odom': []}
    node.create_subscription(LaserScan, '/scan', lambda m: stamps['scan'].append(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda m: stamps['odom'].append(time.monotonic()), qos_profile_sensor_data)
    end = time.monotonic() + a.seconds
    while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.05)
    pubs = sorted({i.node_name for i in node.get_publishers_info_by_topic('/cmd_vel')})
    subs = sorted({i.node_name for i in node.get_subscriptions_info_by_topic('/cmd_vel')})
    for key, label in (('scan', '/scan (라이다)'), ('odom', '/odom (오도메트리)')):
        hz = (len(stamps[key]) - 1) / max(1e-6, stamps[key][-1] - stamps[key][0]) if len(stamps[key]) > 2 else 0.
        if hz >= 5: say(OK, f'{label} {hz:.1f} Hz')
        else: say(FAIL, f'{label} {hz:.1f} Hz → 브링업이 꺼져 있거나 센서 문제 (터미널 A의 브링업 확인)')
    if subs: say(OK, f'/cmd_vel 받는 쪽(모터): {", ".join(subs)}')
    else: say(FAIL, '/cmd_vel을 받는 모터 노드가 없습니다 → 브링업 확인')
    ours = {'loop_motor_guard'}
    foreign = [n for n in pubs if n not in ours]
    if not foreign: say(OK, '/cmd_vel 보내는 다른 프로그램 없음')
    else:
        say(FAIL, f'/cmd_vel을 보내는 다른 프로그램: {", ".join(foreign)} → 이 상태로는 안전장치가 출발을 거부합니다')
        procs = processes(); cands = []
        for n in foreign:
            hit = [(p, c) for p, c in procs if n in c]
            cands += hit
            for p, c in hit: print(f'      "{n}" 후보 PID {p}: {c[:100]}')
        kernels = [(p, c) for p, c in procs if 'ipykernel' in c]
        for p, c in kernels: print(f'      Jupyter 커널 PID {p} (노트북 셀에서 띄운 노드일 수 있음): {c[:80]}')
        print('      해결: 그 프로그램의 터미널에서 Ctrl+C / Jupyter Running 탭에서 해당 노트북 Shutdown / kill <PID>')
        if a.kill_foreign and (cands or kernels):
            targets = cands or kernels
            ans = input(f'      위 {len(targets)}개 프로세스를 종료할까요? [y/N] ').strip().lower()
            if ans == 'y':
                stop([p for p, _ in targets], '다른 /cmd_vel 프로그램')
                node.destroy_node(); rclpy.shutdown(); time.sleep(1.)
                print('      다시 점검합니다...'); os.execv(sys.executable, [sys.executable] + sys.argv)
    node.destroy_node(); rclpy.shutdown()

    print('== 4. 보드 상태 ==')
    try:
        t = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=3).stdout.strip()
        val = int(t.split('=')[1], 16) if '=' in t else 0
        if val & 0xF: say(WARN, f'지금 전압 부족/과열로 CPU가 느려진 상태입니다 ({t}) → 배터리 충전, 냉각 확인')
        elif val: say(WARN, f'부팅 후 전압 부족/과열 이력이 있습니다 ({t})')
        else: say(OK, '전압·온도 정상')
    except Exception as exc: say(WARN, f'전압·온도를 확인하지 못했습니다 (vcgencmd: {type(exc).__name__}) → Pi 전원·스로틀 점검이 빠졌습니다')
    mem = Path('~/pinky_loop_memory').expanduser()
    try: mem.mkdir(parents=True, exist_ok=True); (mem / '.write_test').write_text('ok'); (mem / '.write_test').unlink(); say(OK, f'기록 폴더 쓰기 가능 ({mem})')
    except OSError as exc: say(FAIL, f'기록 폴더에 쓸 수 없습니다: {exc}')
    return finish()

MARKER_PROBE = (
    "import numpy as np, cv2\n"
    "from pinky_loop_racer.config import Config\n"
    "from pinky_loop_racer.markers import MarkerEstimator\n"
    "m = MarkerEstimator(Config())\n"
    "m.process(np.zeros((480, 640, 3), np.uint8))\n"
    "print(cv2.__version__)\n")

def check_markers():
    """Build the real marker detector in a child process: an OpenCV segfault cannot kill preflight."""
    root = Path(__file__).resolve().parents[1]
    try:
        r = subprocess.run([sys.executable, '-c', MARKER_PROBE], cwd=root, capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired:
        say(FAIL, 'ArUco 검사가 30초 안에 끝나지 않았습니다'); return
    if r.returncode == 0:
        say(OK, f'OpenCV {r.stdout.strip()} ArUco 검출기 정상')
    elif r.returncode < 0:
        say(FAIL, f'ArUco 검출기가 신호 {-r.returncode}로 죽었습니다(segfault 등) → OpenCV 버전 확인: python3 -c "import cv2; print(cv2.__version__)"')
    else:
        last = (r.stderr.strip().splitlines() or ['?'])[-1]
        say(FAIL, f'ArUco 검출기를 만들 수 없습니다 ({last[:120]}) → sudo apt install python3-opencv, 또는 --lap-source lidar 로 실행')

def finish():
    print()
    if problems:
        print(f'출발 불가: 문제 {len(problems)}개. 위 [문제] 줄의 해결 방법대로 고친 뒤 다시 실행하세요.'); return 1
    print('출발 가능' + (f' (주의 {len(warnings)}개)' if warnings else '') + '.'); return 0

if __name__ == '__main__':
    try: sys.exit(main())
    except KeyboardInterrupt: sys.exit(2)
