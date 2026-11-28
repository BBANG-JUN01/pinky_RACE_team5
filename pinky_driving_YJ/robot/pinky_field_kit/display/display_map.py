"""레이서 상태 → 팀원 표시 입력(DisplayInputs) / 몸통 LED 색. ROS 없음 (시험 대상).

입력 (모두 로봇 안 토픽, Wi-Fi 안 탐):
  loop/status  레이서 JSON: reason, armed, target_speed, laps, ...
  loop/armed   Bool (guard)
  race/limit   race_solo JSON: reasons, red, laps, lap_times, drs, cap, ...
"""
from pinky_gp_display.display_policy import DisplayInputs, lap_number

IDENTITY = {'A': (0x80, 0x80, 0xFF), 'B': (0x01, 0xDC, 0xE3)}   # 팀 결정 11-27: A #8080FF, B #01DCE3
GREEN = (0, 255, 0)
BASE_SPEED = 0.15      # 평소 상한. 이보다 빠른 목표 속도는 DRS 때만 나온다.
FINISH_WORDS = ('FINISH', 'GRID_STOP', 'DONE')
# 어제(11-27) loop_lcd.py 와 같은 '막혀 정지' 판정. RACE_HOLD(빨간 깃발 등)는 깃발 화면이 맡으므로 뺀다.
BLOCK_WORDS = ('RECOVERY', 'BRAKING', 'BLOCKED', 'NO_PATH', 'NO_OBSERVED_SAFE_PATH', 'PLANNER_HOLD',
               'HEADING_GUARD_HOLD', 'SPEED_LIMIT_ZERO')
FAULT_WORDS = ('TIMEOUT', 'CONTROL_ERROR', 'INVALID')


def _has(text, words):
    t = (text or '').upper()
    return any(w in t for w in words)


def drs_active(status, limit, armed):
    """DRS가 지금 실제로 켜져 있나. 필드 이름이 버전마다 달라도 되게 여러 신호를 본다."""
    if not armed or not status:
        return False
    for key in ('drs_active', 'drs_on'):
        if key in status:
            return bool(status[key])
    if _has(status.get('reason'), ('DRS',)) or _has(status.get('why'), ('+DRS',)):
        return True
    try:
        return float(status.get('target_speed') or 0) > BASE_SPEED + 0.005
    except (TypeError, ValueError):
        return False


def flags(limit):
    # 낱말 단위로 본다: 'CHECKERED' 안에 'RED' 글자가 있어서 부분 문자열로 보면 체커가 빨간 깃발이 된다.
    lim = limit or {}
    words = {str(r).upper() for r in lim.get('reasons') or []} | {str(lim.get('reason') or '').upper()}
    red = bool(lim.get('red')) or bool(words & {'RED', 'RED_FLAG'})
    yellow = any(w.startswith('YELLOW') for w in words)
    checker = bool(lim.get('checkered')) or any(w.startswith('CHECKER') for w in words)
    return red, yellow, checker


def led_color(label, status, limit, armed, custom=None):
    if drs_active(status, limit, armed):
        return GREEN
    return tuple(custom) if custom else IDENTITY.get(label, (255, 255, 255))


def build_inputs(s, now, label='B', timeout=1.5):
    """s: dict(status, status_t, armed, ever_armed, limit, limit_t, run_t0, lap_t0, scan_ok, speed)."""
    inp = DisplayInputs(label=label, sensors_valid=s.get('scan_ok', True), stopped=abs(s.get('speed', 0.)) < 0.02)
    status = s.get('status'); armed = bool(s.get('armed'))
    limit = s.get('limit') if now - s.get('limit_t', -1e9) < 2.0 else None
    if status is None:
        inp.phase = 'IDLE'
        return inp
    if now - s.get('status_t', -1e9) > timeout:
        inp.phase = 'RACING'; inp.stale = ('racer',)
        return inp
    reason = str(status.get('reason') or '')
    laps = (limit or {}).get('laps', status.get('laps')) or 0
    times = list((limit or {}).get('lap_times') or [])
    inp.last_lap_s = times[-1] if times else None
    inp.best_lap_s = min(times) if times else None
    red, yellow, checker = flags(limit)
    stops = set()
    if not s.get('ever_armed'):
        inp.phase = 'GRID_ALIGN'; inp.grid_ready = True
    elif _has(reason, FINISH_WORDS) or (limit or {}).get('finished'):
        inp.phase = 'FINISHED'; inp.finished = True
    else:
        inp.phase = 'FINISHING' if checker else 'RACING'
        if not armed:
            stops.add('FAULT' if _has(reason, FAULT_WORDS) else 'STOPPED')
        elif _has(reason, BLOCK_WORDS):
            stops.add('BLOCKED')
    if red and s.get('ever_armed'):
        stops.add('RED')        # 출발 전에는 어제처럼 늘 GRID READY (출발할 때 go 가 깃발을 초기화)
    inp.restriction = 'YELLOW' if yellow and not red else 'NORMAL'
    inp.checker_active = checker
    inp.lap = lap_number(int(laps), None, inp.finished)
    if s.get('lap_t0') is not None and not inp.finished and s.get('ever_armed'):
        inp.current_lap_s = max(0.0, now - s['lap_t0'])
    inp.drs_active = drs_active(status, limit, armed)
    inp.drs_eligible = bool((limit or {}).get('drs'))
    inp.stop_reasons = frozenset(stops)
    return inp


def green_notice(screen, now, until):
    """어제 lcd_bridge 와 같은 규칙: 노랑/빨강이 풀린 직후 주행 화면이면 배너만 GREEN."""
    from dataclasses import replace
    if now < until and screen.state in ('RACING', 'DRS_ON'):
        return replace(screen, title='GREEN', accent='GREEN')
    return screen


def fresh_state():
    """새 레이서가 준비됐을 때의 표시 상태 (출발 전 = GRID READY). 랩·랩타임·깃발·출발 기록을 모두 지움."""
    return dict(status=None, status_t=-1e9, armed=False, ever_armed=False, limit=None, limit_t=-1e9,
                lap_t0=None, laps_seen=0, scan_t=-1e9, scan_ok=True, speed=0.0)


def reset_for_new_racer(s):
    """s 를 바꾸지 않고, 최근 레이서 상태(status)만 남긴 새 표시 상태를 돌려줌."""
    n = fresh_state()
    n.update(status=s.get('status'), status_t=s.get('status_t', -1e9), scan_t=s.get('scan_t', -1e9))
    return n
