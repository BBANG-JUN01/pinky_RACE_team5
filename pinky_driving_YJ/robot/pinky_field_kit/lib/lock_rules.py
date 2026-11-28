"""출발 잠금 판단 (ROS 없음, 시험 대상).

go.sh 가 출발 직전에 arm_token 파일에 시각을 쓴다. 출발(armed=True)이 보였을 때
  - 토큰이 ARM_WINDOW 초 안에 쓰였고 아직 안 쓴 토큰이면 → ARMED (토큰 소모)
  - 아니면 → REJECT (호출 쪽이 즉시 loop/run false)
정지는 막지 않는다 (정지는 안전한 쪽). stop.sh 토큰이 있으면 STOPPED, 없으면 STOPPED_OTHER.
"""
import json

ARM_WINDOW = 10.0
STOP_WINDOW = 10.0


def read_token(path):
    try:
        with open(path) as f:
            return float(json.load(f)['t'])
    except (OSError, ValueError, KeyError, TypeError):
        return None


class ArmLockRules:
    def __init__(self, arm_path, stop_path, arm_window=ARM_WINDOW, stop_window=STOP_WINDOW):
        self.arm_path, self.stop_path = arm_path, stop_path
        self.arm_window, self.stop_window = arm_window, stop_window
        self.armed = False
        self.used = None      # 이미 쓴 출발 토큰 시각 (같은 토큰으로 두 번 출발 금지)

    def on_armed(self, value, now):
        if value:
            if self.armed:
                return 'SAME'
            t = read_token(self.arm_path)
            if t is not None and t != self.used and -1.0 <= now - t <= self.arm_window:
                self.used = t; self.armed = True
                return 'ARMED'
            return 'REJECT'
        if not self.armed:
            return 'SAME'
        self.armed = False
        t = read_token(self.stop_path)
        return 'STOPPED' if t is not None and -1.0 <= now - t <= self.stop_window else 'STOPPED_OTHER'


GO_STALE = 2.0      # 이보다 오래된 GO 파일은 무시 (어제 남은 파일 등)
GO_WAIT = 3.0       # loop/run 이 아직 안 보이면 이만큼 기다림 (느린 길: 방금 준비한 레이서)


class GoTrigger:
    """go.sh 가 만드는 GO 파일 → 출발 판단 (ROS 없음, 시험 대상).

    take(now): 파일이 있으면 지우고 대기 상태로. 너무 오래된 파일이면 'STALE'.
    step(now, armed, service_ready): 'ARM' | 'ALREADY' | 'NO_SERVICE' | None(할 일 없음/대기 중)
    """

    def __init__(self, path, stale_s=GO_STALE, wait_s=GO_WAIT):
        self.path, self.stale_s, self.wait_s = path, stale_s, wait_s
        self.pending = None      # (받은 시각, 마감 시각)

    def take(self, now):
        import os
        try:
            mtime = os.stat(self.path).st_mtime
        except OSError:
            return None
        try:
            os.remove(self.path)
        except OSError:
            pass
        if now - mtime > self.stale_s:
            return 'STALE'
        self.pending = (now, now + self.wait_s)
        return 'TAKEN'

    def step(self, now, armed, service_ready):
        if self.pending is None:
            return None
        if armed:
            self.pending = None
            return 'ALREADY'
        if service_ready:
            self.pending = None
            return 'ARM'
        if now > self.pending[1]:
            self.pending = None
            return 'NO_SERVICE'
        return None
