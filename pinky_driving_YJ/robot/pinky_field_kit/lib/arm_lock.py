#!/usr/bin/env python3
"""출발 잠금 + 즉시 출발 (로봇에서 상시 실행, go.sh 가 띄움).

즉시 출발 (11-28): go.sh 가 ~/.pinky_field/GO 파일을 만들면, 미리 연결해 둔 loop/run 클라이언트와
깃발 초기화 퍼블리셔로 20 ms 안에 출발시킨다 (어제 go_wait.py + touch ~/GO 와 같은 방식).
결과는 ~/.pinky_field/go_result 한 줄 (go.sh 가 읽어 보여 줌).

출발 잠금 (11-27 몰래 출발 대책): loop/armed 를 지켜보다가
  - 출발(armed=True)이 이 키트의 출발 토큰(arm_token, 최근 ARM_WINDOW 초) 없이 들어오면
    즉시 loop/run false 로 되돌린다.
  - 정지(armed=False)가 stop.sh 토큰 없이 들어오면 막지는 않고 기록만 한다.
  - 둘 다 그 순간 loop/run 을 부를 수 있는 노드 목록을 logs/arm_lock.log 에 남긴다.
"""
import json, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lock_rules import ArmLockRules, GoTrigger  # noqa: E402
from ros_quick import RUN, ARM_TOKEN, RESET_TOPICS, write_token, graph  # noqa: E402

LOGF = os.path.join(RUN, 'logs', 'arm_lock.log')
GO_FILE = os.path.join(RUN, 'GO')
GO_RESULT = os.path.join(RUN, 'go_result')
READY = os.path.join(RUN, 'ready')
PID_FILE = os.path.join(RUN, 'arm_lock.pid')
POLL_S = 0.02


def log(msg):
    line = time.strftime('%F %T ') + msg
    print(line, flush=True)
    try:
        with open(LOGF, 'a') as f:
            f.write(line + '\n')
    except OSError:
        pass


def write_result(text):
    tmp = GO_RESULT + '.tmp'
    with open(tmp, 'w') as f:
        f.write(text + '\n')
    os.replace(tmp, GO_RESULT)


def read_ready():
    try:
        with open(READY) as f:
            return f.read().strip()
    except OSError:
        return None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import Bool, String, Empty
    from std_srvs.srv import SetBool

    class ArmLock(Node):
        def __init__(self):
            super().__init__('pinky_field_arm_lock')
            self.rules = ArmLockRules(ARM_TOKEN, os.path.join(RUN, 'stop_token'))
            self.trigger = GoTrigger(GO_FILE)
            latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.cli = self.create_client(SetBool, 'loop/run')
            self.resets = [self.create_publisher(Empty, t, 10) for t in RESET_TOPICS]
            self.create_subscription(Bool, 'loop/armed', self.armed_cb, latch)
            self.create_subscription(String, 'loop/status', self.status_cb, 1)
            self.last_reason = None; self.go_t = None; self.ready_seen = None; self.ready_cleared = set()
            self.create_timer(POLL_S, self.poll)
            with open(PID_FILE, 'w') as f:
                f.write(str(os.getpid()))
            log('arm_lock 시작: GO 파일로 즉시 출발, go.sh 토큰 없는 출발은 되돌림')

        # --- 즉시 출발 -------------------------------------------------------------
        def send_resets(self):
            for p in self.resets:
                p.publish(Empty())

        def poll(self):
            now = time.time()
            # 새 레이서가 준비되면 미리 깃발·경기 상태 초기화 (출발 순간 기다릴 것이 없게)
            # 토픽마다 따로: PC 비전이 꺼져 있어도 race/solo_reset 은 보내고, PC 가 나중에 붙으면 그때 보냄
            ready = read_ready()
            if ready != self.ready_seen:
                self.ready_seen, self.ready_cleared = ready, set()
            if ready:
                for t, p in zip(RESET_TOPICS, self.resets):
                    if t not in self.ready_cleared and p.get_subscription_count():
                        p.publish(Empty()); self.ready_cleared.add(t)
                        log(f'레이서 준비 (pid {ready}): {t} 미리 보냄 (구독 {p.get_subscription_count()})')
            taken = self.trigger.take(now)
            if taken == 'STALE':
                log('오래된 GO 파일 무시')
            elif taken == 'TAKEN':
                self.go_t = now
            act = self.trigger.step(now, self.rules.armed, self.cli.service_is_ready())
            if act == 'ALREADY':
                write_result('이미 달리는 중 (멈추려면 bash ~/stop.sh)')
            elif act == 'NO_SERVICE':
                write_result('출발 실패: loop/run 서비스 없음 (레이서 꺼짐?)')
                log('GO 받았지만 loop/run 서비스 없음')
            elif act == 'ARM':
                self.send_resets()                          # 출발 순간에도 한 번 더 (기다리지는 않음)
                write_token(ARM_TOKEN, 'go.sh')
                fut = self.cli.call_async(SetBool.Request(data=True))
                fut.add_done_callback(self.arm_done)

        def arm_done(self, fut):
            ms = (time.time() - self.go_t) * 1000 if self.go_t else -1
            try:
                r = fut.result(); ok, msg = bool(r.success), r.message
            except Exception as exc:
                ok, msg = False, repr(exc)
            write_result(f'{"출발!" if ok else "출발 실패:"} {msg} ({ms:.0f} ms)')
            log(f'GO → loop/run true: {ok} {msg} ({ms:.0f} ms)')

        # --- 출발 잠금 -------------------------------------------------------------
        def status_cb(self, m):
            try:
                self.last_reason = json.loads(m.data).get('reason')
            except ValueError:
                pass

        def armed_cb(self, m):
            verdict = self.rules.on_armed(bool(m.data), time.time())
            if verdict == 'REJECT':
                self.disarm()
                log('외부 출발 명령 거부 → 정지시킴. 보낼 수 있는 노드: ' + self.who())
            elif verdict == 'ARMED':
                log('출발 (go.sh)')
            elif verdict == 'STOPPED':
                log('정지 (stop.sh)')
            elif verdict == 'STOPPED_OTHER':
                log(f'정지 (stop.sh 아님: 레이서 안전장치/결승이거나 외부 명령, 마지막 상태={self.last_reason}). '
                    '보낼 수 있는 노드: ' + self.who())

        def disarm(self):
            if self.cli.service_is_ready():
                self.cli.call_async(SetBool.Request(data=False))
            else:
                log('loop/run 서비스가 안 보여 되돌리지 못함')

        def who(self):
            try:
                g = graph(self)
                return json.dumps({k: v for k, v in g.items() if v}, ensure_ascii=False)
            except Exception as exc:
                return repr(exc)

    rclpy.init()
    n = ArmLock()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if open(PID_FILE).read().strip() == str(os.getpid()):
                os.remove(PID_FILE)
        except OSError:
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
