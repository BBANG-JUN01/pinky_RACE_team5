"""D/S01. 최종 모터 명령 결정 로직 (ROS 비의존).

CommandGuard(제어권·신선도·속도 제한) + HealthMonitor(센서·heartbeat timeout)
+ 정지 사유(E-stop latch, enable)를 묶는다. 시각은 모두 같은 프로세스의 monotonic 초.

안전 규칙
- 시작 상태는 disabled. enable은 fault와 E-stop이 모두 없을 때만 허용한다.
- 센서/heartbeat timeout이 생기면 enable을 자동 해제한다. timeout이 사라져도
  자동 재출발하지 않고 다시 enable해야 한다.
- E-stop은 latch. 입력이 False가 된 뒤 release를 호출해야 풀리고,
  release는 enable을 켜지 않는다 (정지 해제와 출발 승인은 별도 단계).
"""
from dataclasses import dataclass, field
import math

from .command_guard import CommandGuard, Velocity
from .robot_health import HealthMonitor


@dataclass(frozen=True)
class GuardOutput:
    linear: float
    angular: float
    reason: str
    active_reasons: tuple
    latched_estop: bool
    enabled: bool


@dataclass
class GuardCore:
    guard: CommandGuard
    health: HealthMonitor
    phase: str = 'RACING'
    enabled: bool = False
    estop_latched: bool = False
    estop_input: bool = False
    disable_reason: str = 'STARTUP'
    commands: dict = field(default_factory=dict)

    # --- 입력 -------------------------------------------------------------
    def on_command(self, source, linear, angular, now):
        self.commands[source] = Velocity(source, float(linear), float(angular), now)

    def on_input(self, name, now):
        """센서·heartbeat 수신. 같은 monotonic 값이 반복되면 무시한다."""
        try:
            self.health.touch(name, now)
        except ValueError:
            pass

    def on_estop(self, active):
        self.estop_input = bool(active)
        if self.estop_input:
            self.estop_latched = True
            self._disable('ESTOP')

    # --- 운영자 요청 ------------------------------------------------------
    def release_estop(self):
        if self.estop_input:
            return False, 'ESTOP_INPUT_STILL_ACTIVE'
        self.estop_latched = False
        return True, 'ESTOP_RELEASED_STILL_DISABLED'

    def set_enabled(self, enable, now):
        if not enable:
            self._disable('OPERATOR')
            return True, 'DISABLED'
        if self.estop_latched:
            return False, 'ESTOP_LATCHED'
        faults = self.health.faults(now)
        if faults:
            return False, 'FAULTS:' + ','.join(faults)
        self.enabled = True
        self.disable_reason = ''
        # enable 이전에 쌓인 명령으로 출발하지 않도록 비운다.
        self.commands.clear()
        return True, 'ENABLED'

    # --- 주기 처리 --------------------------------------------------------
    def tick(self, now):
        faults = self.health.faults(now)
        if faults and self.enabled:
            self._disable('FAULT')
        source = CommandGuard.SOURCES.get(self.phase)
        command = self.commands.get(source) if source else None
        linear, angular, reason = self.guard.evaluate(
            command, now, self.phase,
            stops=('ESTOP',) if self.estop_latched else (),
            health_faults=faults, enabled=self.enabled)
        if not all(math.isfinite(v) for v in (linear, angular)):
            linear, angular, reason = 0., 0., 'INVALID_OUTPUT'
        return GuardOutput(linear, angular, reason,
                           self._active_reasons(faults, reason),
                           self.estop_latched, self.enabled)

    def _disable(self, why):
        self.enabled = False
        self.disable_reason = why

    def _active_reasons(self, faults, reason):
        reasons = []
        if self.estop_latched:
            reasons.append('ESTOP')
        if not self.enabled:
            reasons.append('DISABLED:' + (self.disable_reason or 'UNKNOWN'))
        reasons += ['TIMEOUT:' + f for f in faults]
        if reason not in ('OK', 'DISABLED_OR_STOP'):
            reasons.append(reason)
        return tuple(reasons)
