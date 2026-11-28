"""D/S08~S10 · 기획서 v1.2 19~21장: 최종 적용 상태 → 후면 LED 패턴 + 전면 LCD 화면.

ROS·장치와 무관한 순수 로직이다. display_node가 토픽을 DisplayInputs로 모아 select()를
호출하고, 결과 Screen을 LED·LCD 출력부에 넘긴다.

기획서 규칙 요약
- 19장: 상태별 후면 LED 색·점멸과 전면 LCD 문구. 초록은 DRS '실제 활성'일 때만.
- 20장: 우선순위 = 비상/장치 이상 → 레드 → 사람·충돌 정지 → 페널티 → 종료 절차
        → SC → 옐로 → DRS 활성 → 일반 주행·준비. 여러 정지 사유는 최우선 원인을 크게,
        나머지는 보조 문구. 입력이 오래되면 DRS 표시 해제 + 상태 이상 표시.
- 21장: 정상 주행 화면 = 상단 로봇·순위·랩, 중앙 CURRENT, 하단 LAST/BEST.
        첫 랩 LAST·BEST는 --:--.--. 정지·페널티 중에도 랩 시계는 흐르고,
        레드 종료나 완주 시 고정한다.

색상·점멸 주기는 기획서의 '설계 제안'이며 실물 가시성 확인 후 config에서 조정한다.
"""
from dataclasses import dataclass
import math

from pinky_gp_display.display_manager import format_time

# ---------------------------------------------------------------- LED

#: LED 색 이름 → RGB (기획서 19장 제안 색). WHITE_DIM은 '낮은 밝기의 흰색'.
LED_COLORS = {
    'OFF': (0, 0, 0),
    'WHITE': (255, 255, 255),
    'WHITE_DIM': (40, 40, 40),
    'BLUE': (0, 70, 255),
    'GREEN': (0, 255, 0),
    'YELLOW': (255, 160, 0),
    'RED': (255, 0, 0),
    'MAGENTA': (255, 0, 190),
}

SOLID, BLINK, SLOW_BLINK = 'SOLID', 'BLINK', 'SLOW_BLINK'


@dataclass(frozen=True)
class LedCommand:
    color: str
    pattern: str = SOLID


def led_rgb(cmd, now, blink_period_s=0.5, slow_blink_period_s=1.2, colors=LED_COLORS):
    """현재 시각(now, monotonic s)에 LED가 내야 할 RGB. 점멸은 50% duty."""
    rgb = colors.get(cmd.color, colors['RED'])
    if cmd.pattern == SOLID:
        return rgb
    period = blink_period_s if cmd.pattern == BLINK else slow_blink_period_s
    if period <= 0 or not math.isfinite(now):
        return rgb
    return rgb if (now % period) < period / 2 else colors['OFF']


# ---------------------------------------------------------------- 입력

#: 정지 사유 표시 순서 (20장 우선순위와 같은 순서).
REASON_ORDER = ('ESTOP', 'FAULT', 'TIMEOUT', 'RED', 'PERSON', 'COLLISION',
                'PENALTY', 'BLOCKED')
DEVICE_FAULTS = frozenset({'ESTOP', 'FAULT', 'TIMEOUT'})
SAFETY_STOPS = frozenset({'PERSON', 'COLLISION'})

#: 경기 제한(SC/YELLOW)과 DRS가 의미 있는 단계
RACE_PHASES = frozenset({'RACING', 'FINISHING'})
#: 각 단계에서 신선해야 하는 입력 (display_node가 stale 판정에 사용)
REQUIRED_BY_PHASE = {
    'IDLE': ('control',),
    'CHECKING': ('control', 'status'),
    'RECON': ('control', 'motion', 'stop_state', 'status'),
    'MAP_READY': ('control', 'status'),
    'GRID_ALIGN': ('control', 'motion', 'stop_state', 'status'),
    'STARTING': ('control', 'motion', 'stop_state', 'status'),
    'RACING': ('control', 'motion', 'progress', 'stop_state', 'status'),
    'FINISHING': ('control', 'motion', 'progress', 'stop_state', 'status'),
    'FINISHED': ('control', 'progress'),
    'ABORTED': ('control',),
}


def sort_reasons(reasons):
    order = {r: i for i, r in enumerate(REASON_ORDER)}
    return tuple(sorted(set(reasons), key=lambda r: (order.get(r, len(order)), r)))


@dataclass
class DisplayInputs:
    """display_node가 최신 토픽 값으로 채우는 표시 입력. 미수신 값은 None."""
    label: str = 'A'                    # LCD에 보일 로봇 이름 (A/B)
    grid_slot: int | None = None        # 출발 칸 번호 1/2
    phase: str | None = None            # RaceControl.phase. None = 미수신
    restriction: str = 'NORMAL'         # RaceControl.restriction
    checker_active: bool = False
    start_authorized: bool = False
    stop_reasons: frozenset = frozenset()   # MotionStatus.stop_reasons ∪ StopState.active_reasons
    latched_estop: bool = False
    sensors_valid: bool = True          # RobotStatus.sensors_valid
    drs_eligible: bool = False
    drs_active: bool = False
    drs_limited: bool = False           # 자격은 있으나 앞차·코너 제한으로 추가 출력 억제
    penalty_active: bool = False        # EffectState(kind=PENALTY).active
    penalty_remaining: float | None = None
    lap: int | None = None              # 진행 중인 랩 번호(1부터)
    target_laps: int | None = None
    rank: int | None = None
    current_lap_s: float | None = None  # lap_clock()으로 보간한 값
    last_lap_s: float | None = None
    best_lap_s: float | None = None
    finished: bool = False              # 이 로봇 완주
    stopped: bool = False               # 실제 정차 (측정 속도)
    grid_ready: bool = False
    phase_elapsed_s: float | None = None    # 현재 단계 경과 (RECON 표시용)
    start_lights: int | None = None     # 출발등 점등 개수 (선택 입력)
    start_lights_total: int = 5
    stale: tuple = ()                   # 오래되었거나 없는 필수 입력 이름


# ---------------------------------------------------------------- 출력

LAYOUT_LAP, LAYOUT_ALERT, LAYOUT_PHASE, LAYOUT_RESULT = 'LAP', 'ALERT', 'PHASE', 'RESULT'


@dataclass(frozen=True)
class Screen:
    """LED 한 개 명령 + LCD 한 화면. 같은 값이면 같은 화면(재전송 생략 기준)."""
    state: str                  # display_state (관제 보고용)
    primary_reason: str
    led: LedCommand
    layout: str
    accent: str                 # LCD 강조색 (LED_COLORS 이름)
    title: str = ''             # ALERT/PHASE/RESULT 큰 글자, LAP의 배너
    detail: str = ''
    header: str = ''            # 'A  P1  LAP 2/3'
    current: str = '--:--.--'
    last: str = '--:--.--'
    best: str = '--:--.--'
    status: str = ''            # 하단 상태 줄 ('DRS READY' 등)
    secondary: tuple = ()       # 보조 정지 사유
    drs_eligible: bool = False
    drs_active: bool = False
    penalty_remaining: float | None = None
    lap: int | None = None
    rank: int | None = None

    def static_key(self):
        """시계 숫자를 뺀 화면 키. 정적 화면 캐시에 사용."""
        return (self.layout, self.accent, self.title, self.detail, self.header,
                self.status, self.secondary)


def header_text(inp):
    rank = f'P{inp.rank}' if inp.rank else 'P-'
    if inp.lap is None:
        lap = 'LAP -'
    elif inp.target_laps:
        lap = f'LAP {min(inp.lap, inp.target_laps)}/{inp.target_laps}'
    else:
        lap = f'LAP {inp.lap}'
    return f'{inp.label}  {rank}  {lap}'


def penalty_text(remaining):
    if remaining is None or not math.isfinite(remaining):
        return 'WAIT STOP'      # 실제 정지 확인 전 (페널티 계시는 정지 후 시작)
    return f'{max(0.0, remaining):.1f} s'


def select(inp):
    """기획서 20장 우선순위로 표시 하나를 고른다."""
    reasons = set(inp.stop_reasons) - {'FINISHED'}
    if inp.latched_estop:
        reasons.add('ESTOP')
    ordered = sort_reasons(reasons)
    times = dict(current=format_time(inp.current_lap_s), last=format_time(inp.last_lap_s),
                 best=format_time(inp.best_lap_s))
    common = dict(header=header_text(inp), lap=inp.lap, rank=inp.rank,
                  penalty_remaining=inp.penalty_remaining, drs_eligible=inp.drs_eligible,
                  **times)

    def alert(state, reason, led, accent, title, detail, **kw):
        secondary = tuple(r for r in ordered if r != reason)
        return Screen(state, reason, led, LAYOUT_ALERT, accent, title, detail,
                      secondary=secondary, **{**common, **kw})

    # 1) 비상 또는 장치 이상: 입력 없음/오래됨, 센서 이상, ESTOP·FAULT·TIMEOUT
    if inp.phase is None or inp.stale or not inp.sensors_valid or reasons & DEVICE_FAULTS:
        if 'ESTOP' in reasons:
            return alert('ESTOP', 'ESTOP', LedCommand('RED'), 'RED', 'E-STOP', 'EMERGENCY STOP')
        if inp.phase is None:
            cause = 'NO RACE DATA'
        elif inp.stale:
            cause = 'NO DATA: ' + ','.join(inp.stale).upper()
        elif not inp.sensors_valid:
            cause = 'SENSOR'
        else:
            cause = next(r for r in ordered if r in DEVICE_FAULTS)
        return alert('FAULT', 'FAULT', LedCommand('RED'), 'RED', 'FAULT', cause)

    # 2) 레드 종료: 해제 없음
    if inp.phase == 'ABORTED' or 'RED' in reasons:
        return alert('RED', 'RED', LedCommand('RED'), 'RED', 'RED', 'RACE ABORTED')

    # 3) 사람·충돌 위험 정지
    safety = [r for r in ordered if r in SAFETY_STOPS]
    if safety:
        return alert('STOP', safety[0], LedCommand('RED'), 'RED', 'STOP', safety[0])

    # 4) 외부 페널티: 남은 정지 시간을 크게
    if 'PENALTY' in reasons or inp.penalty_active:
        return alert('PENALTY', 'PENALTY', LedCommand('MAGENTA'), 'MAGENTA', 'PENALTY',
                     penalty_text(inp.penalty_remaining))

    # 기타 정지 사유(BLOCKED 등)도 이동 불가이므로 적색 정지로 표시
    if ordered:
        return alert('STOP', ordered[0], LedCommand('RED'), 'RED', 'STOP', ordered[0])

    # 5) 종료 절차: 주행 중엔 기본 표시, 정차 후 흰색 점멸
    if inp.finished or inp.phase == 'FINISHED':
        led = LedCommand('WHITE', BLINK) if inp.stopped else LedCommand('WHITE_DIM')
        rank = f'P{inp.rank}' if inp.rank else 'P-'
        return Screen('FINISHED', 'FINISHED', led, LAYOUT_RESULT, 'WHITE', 'FINISHED', rank,
                      **common)

    if inp.phase in RACE_PHASES:
        # 6) 세이프티카 / 7) 옐로: 상태를 유지하면서 현재 랩 시간도 표시
        if inp.restriction == 'SC':
            return Screen('SC', 'SC', LedCommand('YELLOW', SLOW_BLINK), LAYOUT_LAP, 'YELLOW',
                          'SC', status='NO OVERTAKING', **common)
        if inp.restriction == 'YELLOW':
            return Screen('YELLOW', 'YELLOW', LedCommand('YELLOW', BLINK), LAYOUT_LAP, 'YELLOW',
                          'YELLOW', status='NO OVERTAKING', **common)
        banner = 'CHECKER' if inp.phase == 'FINISHING' or inp.checker_active else ''
        # 8) DRS 실제 활성만 초록
        if inp.drs_active:
            return Screen('DRS_ON', 'DRS_ON', LedCommand('GREEN'), LAYOUT_LAP, 'GREEN', banner,
                          status='DRS ON', drs_active=True, **common)
        # 9) 일반 주행
        status = 'DRS LIMITED' if inp.drs_limited else ('DRS READY' if inp.drs_eligible else '')
        return Screen('RACING', 'RACING', LedCommand('WHITE_DIM'), LAYOUT_LAP, 'WHITE', banner,
                      status=status, **common)

    # 준비 단계 (19장 표: 정찰 / 그리드 / 출발 대기)
    if inp.phase == 'RECON':
        return Screen('RECON', 'RECON', LedCommand('BLUE', SLOW_BLINK), LAYOUT_PHASE, 'BLUE',
                      'RECON', format_time(inp.phase_elapsed_s), **common)
    if inp.phase == 'GRID_ALIGN':
        slot = f'GRID {inp.grid_slot}' if inp.grid_slot else 'GRID'
        if inp.grid_ready:
            return Screen('GRID_READY', 'GRID_READY', LedCommand('WHITE'), LAYOUT_PHASE, 'WHITE',
                          slot, 'READY', **common)
        return Screen('GRID', 'GRID', LedCommand('BLUE'), LAYOUT_PHASE, 'BLUE', slot,
                      'ALIGNING', **common)
    if inp.phase == 'STARTING':
        if inp.start_lights is not None:
            n = max(0, min(inp.start_lights, inp.start_lights_total))
            detail = 'LIGHTS ' + 'O' * n + '-' * (inp.start_lights_total - n)
        else:
            detail = 'START LIGHTS'
        return Screen('START_WAIT', 'START_WAIT', LedCommand('WHITE'), LAYOUT_PHASE, 'WHITE',
                      'WAIT', detail, **common)
    # IDLE / CHECKING / MAP_READY 등 그 밖의 준비 상태
    return Screen('READY', inp.phase, LedCommand('BLUE'), LAYOUT_PHASE, 'BLUE',
                  inp.phase.replace('_', ' '), 'PREPARING', **common)


# ---------------------------------------------------------------- 시계

def lap_clock(current_lap_s, received_at, now, running, max_extrapolate_s=2.0):
    """RaceProgress.current_lap_s를 받은 뒤 흐른 시간만큼 LCD 시계를 진행시킨다.

    경기 관리자가 주는 값을 기준으로 수신 후 경과(같은 프로세스 monotonic)만 더한다.
    running=False(완주·레드·경기 전)이면 받은 값 그대로 고정한다.
    수신이 max_extrapolate_s 이상 끊기면 더 진행하지 않는다(그 전에 stale로 FAULT 표시).
    """
    if current_lap_s is None or not math.isfinite(current_lap_s) or current_lap_s < 0:
        return None
    if not running or received_at is None:
        return current_lap_s
    return current_lap_s + min(max(0.0, now - received_at), max_extrapolate_s)


def lap_number(completed_laps, target_laps, finished):
    """진행 중인 랩 번호. 완주 후에는 완료 랩 수를 그대로 쓴다."""
    if completed_laps is None:
        return None
    if finished:
        return completed_laps
    lap = completed_laps + 1
    return min(lap, target_laps) if target_laps else lap


def demo():
    base = dict(label='A', phase='RACING', lap=2, target_laps=3, rank=1,
                current_lap_s=12.34, last_lap_s=28.45, best_lap_s=28.45)
    cases = {
        'normal': DisplayInputs(**base),
        'drs_ready': DisplayInputs(**base, drs_eligible=True),
        'drs_on': DisplayInputs(**base, drs_eligible=True, drs_active=True),
        'drs_on_person': DisplayInputs(**base, drs_active=True, stop_reasons=frozenset({'PERSON'})),
        'sc': DisplayInputs(**{**base, 'restriction': 'SC'}),
        'penalty': DisplayInputs(**base, stop_reasons=frozenset({'PENALTY'}), penalty_remaining=4.2),
        'stale': DisplayInputs(**base, drs_active=True, stale=('motion',)),
    }
    out = {}
    for name, inp in cases.items():
        s = select(inp)
        out[name] = {'led': f'{s.led.color}/{s.led.pattern}', 'state': s.state,
                     'title': s.title, 'detail': s.detail, 'status': s.status}
    return out


def main(args=None):
    from pinky_gp_core.guide_cli import run
    run('display/display_policy', demo, args)


if __name__ == '__main__':
    main()
