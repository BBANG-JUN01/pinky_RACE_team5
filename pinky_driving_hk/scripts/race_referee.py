#!/usr/bin/env python3
"""1인 1로봇 레이싱 심판 (PC). 운전은 각 로봇의 race_brain 이 하고, 이 스크립트는 출발·감시·종료만 한다.

  python3 scripts/race_referee.py                       # 실물 2대 (fastdds_peers_both.xml, domain A 17 / B 13)
  python3 scripts/race_referee.py --only robot_a        # A 한 대 (fastdds_peers_robot_a.xml 로 실행: both 면 B 쪽에도 신호가 가고
                                                        #  같은 domain 의 다른 로봇까지 섞임, 11-27 실물)
  --go-file /tmp/team5_go : guard 를 미리 켜 두고 scripts/go.sh 를 실행하는 순간 출발
  python3 scripts/race_referee.py --domains robot_a=91,robot_b=92   # 시뮬

1. 두 lap_follower READY 확인 → 두 guard enable → 두 nav/start (동시 출발)
2. 감시: 각 로봇 brain 상태(행동 변화) 출력, 두 로봇 중심거리 < touch_dist 면 둘 다 E-stop (심판 안전장치)
3. 둘 다 결승(또는 DONE/FAILED) 또는 timeout → 두 guard disable, 순위·랩타임 출력
"""
import argparse, json, math, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from pair_start import DOMAINS, Robot  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from pinky_gp_interfaces.msg import StopState  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--domains', default='')
    ap.add_argument('--only', default='', help='한 대만: robot_a 등 (나머지 로봇 무시)')
    ap.add_argument('--timeout', type=float, default=400.0)
    ap.add_argument('--touch-dist', type=float, default=0.13)
    ap.add_argument('--start-light', action='store_true', help='출발등 GO(vision_bridge race_event.start)를 기다렸다가 출발')
    ap.add_argument('--start-light-timeout', type=float, default=300.0)
    ap.add_argument('--go-file', default='', help='guard 를 미리 켜 두고 이 파일이 생기면 바로 출발 (scripts/go.sh 가 만듦)')
    a = ap.parse_args()
    for kv in filter(None, a.domains.split(',')):
        k, v = kv.split('='); DOMAINS[k] = int(v)
    bots = {r: Robot(r) for r in DOMAINS if not a.only or r in a.only.split(',')}
    for b in bots.values():
        b.brain = None; b.last_act = None; b.ev = None; b.last_ev = None; b.guard = None
        b.node.create_subscription(StopState, f'/{b.rid}/gp/stop_state', lambda m, b=b: setattr(b, 'guard', list(m.active_reasons)), 10)
        b.go_pub = b.node.create_publisher(Empty, f'/{b.rid}/gp/race_go', 10)
        b.reset_pub = b.node.create_publisher(Empty, f'/{b.rid}/gp/race_event_reset', 10)
        b.flag_reset_pub = b.node.create_publisher(Empty, '/vision/flag_reset', 10)
        b.node.create_subscription(String, f'/{b.rid}/gp/race_event', lambda m, b=b: setattr(b, 'ev', json.loads(m.data)), 10)
        b.node.create_subscription(String, f'/{b.rid}/gp/brain/status', lambda m, b=b: setattr(b, 'brain', json.loads(m.data)), 10)
    spin = lambda: [b.spin() for b in bots.values()]
    t0 = time.monotonic()
    while any(b.st is None or b.st['state'] != 'READY' or b.brain is None for b in bots.values()):
        spin()
        if time.monotonic() - t0 > 120:   # Wi-Fi DDS 매칭이 느릴 수 있음
            raise SystemExit('READY/brain 대기 실패: ' + ', '.join(f'{r}={b.st and b.st["state"]} brain={b.brain is not None}' for r, b in bots.items()))
    for _ in range(25):
        spin(); time.sleep(0.02)
    print('READY: ' + ', '.join(f'{r} lane {b.st.get("lane")}' for r, b in bots.items()), flush=True)
    if a.start_light:
        print('출발등 대기 (race_event start)...', flush=True); t1 = time.monotonic()
        while not any((b.ev or {}).get('start') for b in bots.values()):
            spin()
            if time.monotonic() - t1 > a.start_light_timeout:
                raise SystemExit('출발등 GO 없음 (timeout)')
            if any((b.ev or {}).get('aborted') for b in bots.values()):
                raise SystemExit('출발 전 RED')
        print('출발등 GO: ' + ', '.join(f'{b.rid}={(b.ev or {}).get("start")}' for b in bots.values()), flush=True)
    def disabled(b):
        return b.guard is not None and any(r.startswith('DISABLED') for r in b.guard)

    def set_enable(b, on, tries=4):
        """Wi-Fi 에서 응답이 유실될 수 있어 재시도 + guard stop_state 로 실제 상태 확인."""
        for k in range(tries):
            try:
                r = b.call(b.enable, SetBool.Request(data=on), timeout=6); ok = r.success
            except RuntimeError as e:
                print(f'{b.rid} enable({on}) 응답 없음 ({e}), 상태 확인', flush=True); ok = None
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.5:
                spin()
            if b.guard is not None and disabled(b) != on:
                print(f'{b.rid} enable({on}) 확인: guard {b.guard}', flush=True); return True
            if ok and b.guard is None:
                return True
        return False

    t0 = time.monotonic(); last = 0; order = []; touched = False
    try:
        for b in bots.values():
            if not set_enable(b, True):
                raise RuntimeError(f'{b.rid} enable 실패')
        if a.go_file:   # 출발 버튼: Wi-Fi 로 느린 enable 을 미리 끝내 두고, 버튼 즉시 race_go
            gp = Path(a.go_file); gp.unlink(missing_ok=True)
            print(f'출발 버튼 대기 ({gp} 생성 시 출발)...', flush=True)
            while not gp.exists():
                spin(); time.sleep(0.02)
            gp.unlink(missing_ok=True); print('출발 버튼 눌림', flush=True)
            # 출발 전에 보인 깃발(체커 시험 등)이 남지 않게 경기 이벤트 초기화 (11-27: 출발 전 체커 → 출발하자마자 CHECKERED)
            for b in bots.values():
                b.ev = None
                for _ in range(3):
                    b.reset_pub.publish(Empty()); b.flag_reset_pub.publish(Empty()); spin(); time.sleep(0.05)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 0.6:
                spin()
            print('경기 이벤트 초기화: ' + ', '.join(f"{b.rid}={(b.ev or {}).get('why')}" for b in bots.values()), flush=True)
        # 동시 출발: race_go 를 1.5 s 반복 발행 → 각 로봇 brain 이 자기 nav/start 를 로컬로 호출
        t1 = time.monotonic()
        while time.monotonic() - t1 < 1.5 and not all(b.st['state'] == 'RUNNING' for b in bots.values()):
            for b in bots.values():
                b.go_pub.publish(Empty())
            spin(); time.sleep(0.05)
        # Wi-Fi 로 상태가 몇 초 늦게 올 수 있음 (11-27 실물: 로봇은 출발했는데 5 s 안에 RUNNING 을 못 받아 중단)
        # → 12 s 까지 기다리고, 그 사이 race_go 도 계속 보냄 (READY 인 로봇만 반응, 이미 출발한 로봇은 무시)
        t1 = time.monotonic()
        while time.monotonic() - t1 < 12 and not all(b.st['state'] in ('RUNNING', 'DONE') for b in bots.values()):
            for b in bots.values():
                if b.st['state'] == 'READY' and time.monotonic() - t1 < 6:
                    b.go_pub.publish(Empty())
            spin(); time.sleep(0.05)
        print('START ' + ', '.join(f'{b.rid}:{b.st["state"]}' for b in bots.values()), flush=True)
        if not all(b.st['state'] == 'RUNNING' for b in bots.values()):
            raise RuntimeError('출발 확인 실패 -> 둘 다 정지')
        # 실제로 움직였는지 확인 (상태 RUNNING 직후 goal 거부로 FAILED 되는 경우가 있음: 11-27 실물 B)
        p0 = {b.rid: (b.st['x'], b.st['y']) for b in bots.values()}; t1 = time.monotonic()
        while time.monotonic() - t1 < 4.0 and not all(math.dist(p0[b.rid], (b.st['x'], b.st['y'])) > 0.05 for b in bots.values()):
            spin()
            if any(b.st['state'] in ('FAILED', 'REFUSED') for b in bots.values()):
                break
        moved = {b.rid: round(math.dist(p0[b.rid], (b.st['x'], b.st['y'])), 3) for b in bots.values()}
        print(f'출발 이동 확인 {moved} 상태 ' + ', '.join(f'{b.rid}:{b.st["state"]}' for b in bots.values()), flush=True)
        if not all(v > 0.05 for v in moved.values()) or any(b.st['state'] != 'RUNNING' for b in bots.values()):
            raise RuntimeError('한 대 이상 출발 못 함 -> 둘 다 정지 (불공정 출발 방지)')
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.timeout:
            spin(); now = time.monotonic() - t0
            if any((b.ev or {}).get('aborted') for b in bots.values()):
                print(f'{now:6.1f}s RED -> 경기 중단, 두 로봇 정지', flush=True); break
            for b in bots.values():
                evw = (b.ev or {}).get('why')
                if evw != b.last_ev and b.ev is not None:
                    print(f'{now:6.1f}s {b.rid} EVENT {evw}', flush=True); b.last_ev = evw
                br = b.brain or {}
                if br.get('act') != b.last_act and br.get('act'):
                    print(f'{now:6.1f}s {b.rid} {br["act"]}: {br.get("why")} (opp {br.get("opp_along")})', flush=True); b.last_act = br['act']
                if b.st and b.st.get('finished') and b.rid not in order:
                    order.append(b.rid); print(f'{now:6.1f}s {b.rid} FINISH #{len(order)} {b.st.get("finish_time")} s laps {b.st.get("lap_times")}', flush=True)
            A, B = (list(bots.values()) * 2)[:2]
            if A is not B and A.st and B.st and not touched and now > 1.0 and math.dist((A.st['x'], A.st['y']), (B.st['x'], B.st['y'])) < a.touch_dist:
                touched = True; print(f'{now:6.1f}s TOUCH 거리 < {a.touch_dist} -> 둘 다 E-stop', flush=True); A.estop(); B.estop(); break
            if now - last > 2.0:
                last = now
                print(f'{now:6.1f}s ' + ' | '.join(f"{b.rid} {b.st['state']} p{b.st['progress']} {(b.brain or {}).get('act')} {b.st.get('lane')} v{b.st.get('speed')} opp {(b.brain or {}).get('opp_along')}" for b in bots.values()), flush=True)
            if all(b.st['state'] in ('DONE', 'FAILED') for b in bots.values()):
                break
            bad = [b.rid for b in bots.values() if b.st['state'] == 'FAILED' and not b.st.get('finished')]
            if bad:   # 결승 전 한 대가 주행 불가 → 경기 중단 (나머지 혼자 달리지 않게)
                print(f'{now:6.1f}s {bad} FAILED (결승 전) -> 경기 중단, 둘 다 정지', flush=True); break
    finally:
        for b in bots.values():
            try:
                ok = set_enable(b, False, tries=3)
            except Exception as e:
                ok = False; print(f'{b.rid} disable 예외 {e}', flush=True)
            print(f'{b.rid} disabled {ok}', flush=True)
            if not ok:
                print(f'{b.rid} disable 확인 실패 -> E-stop', flush=True); b.estop()
    # 순위: 완료 바퀴 수 많은 순 → 결승 시간 빠른 순 (체커 후 각자 다음 결승선에서 끝나므로 바퀴 수가 다를 수 있음)
    fin = sorted((b for b in bots.values() if b.st.get('finished')),
                 key=lambda b: (-(b.st.get('laps_done') or 0), b.st.get('finish_time') or 1e9))
    summ = {b.rid: {'state': b.st['state'], 'laps_done': b.st.get('laps_done'), 'finish_time': b.st.get('finish_time'),
                    'lap_times': b.st.get('lap_times'), 'place': fin.index(b) + 1 if b in fin else None,
                    'event': (b.ev or {}).get('why')} for b in bots.values()}
    print('SUMMARY ' + json.dumps(summ, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
