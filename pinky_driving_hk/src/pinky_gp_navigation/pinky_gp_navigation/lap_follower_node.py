"""A/S04. path.json 폐곡선을 구간별 FollowPath goal로 보내 laps 바퀴 주행. 로봇에서 실행.

- 시작: TF(map->base_footprint)로 가장 가까운 경로점을 찾는다. max_start_offset보다 멀면 거부.
- 진행: TF 위치를 경로 인덱스 창(뒤 3, 앞 8점)에서 추적 (controller feedback은 전환 직후 0이 와서 쓰지 않음).
- 전환: 현재 구간 끝까지 handoff_m 이하로 남으면, 로봇 2점 뒤에서 시작하는 다음 구간 goal로 선점.
- 종료: 마지막 구간 성공 → DONE. 최신 goal이 실패/취소되면 FAILED (이전 goal 결과는 무시).
- 실제 모터 출력은 controller_server → /<robot_id>/gp/cmd_vel/nav → guard 경로로만 나간다.
- publish_initial_pose:=true 면 시작 전에 path 첫 점 자세로 /initialpose를 1회 발행 (AMCL 초기화).
- auto_start:=false 면 READY에서 대기, /<robot_id>/gp/nav/start (Trigger) 호출 시 출발 (2대 시차 출발용).
- 실패(앞 로봇 때문에 RPP collision 정지 등) 시 retry_delay 후 현재 위치에서 재전송, 최대 max_retries회.
- RUNNING 중 /<robot_id>/gp/nav/status 에 status_period 주기로 {progress, x, y, lane, speed} 발행 (간격 감시용).
- path.json 에 lanes(center/main/pass 횡오프셋)가 있으면 /<robot_id>/gp/nav/mode (String JSON {lane, speed}) 로
  차선 변경(lane_blend_m 에 걸쳐 부드럽게, 즉시 재전송)과 속도(controller FollowPath.desired_linear_vel) 변경.
  speed <= 0 이면 HOLD(goal 취소, 정지), 다시 > 0 이면 현재 위치부터 재개. (S09 추월 시뮬용)
- 공통 결승선(finish_index >= 0, 보통 0 = 출발선): 출발 위치에서 grid_tol_m 이내 뒤쪽까지는 '선 위'로 보고
  다음 선 통과를 0바퀴로, laps 번째 통과가 결승. 결승 후 runoff_m 더 달려 비켜선 뒤 DONE.
  status: laps_done, lap_times[s], finished, finish_time (출발=RUNNING 진입 기준). mode JSON {runoff: m} 로 변경 가능
  (2대: 먼저 결승한 차는 길게, 나중 차는 짧게 → 서로 길을 막지 않음).
"""
import json
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .lap_segments import nearest_index, next_segment, track_progress


def yaw_to_q(yaw):
    return 0., 0., math.sin(yaw / 2), math.cos(yaw / 2)


class LapFollower(Node):
    def __init__(self):
        super().__init__('gp_lap_follower')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.robot_id = p('robot_id', 'robot_a')
        path_file = p('path_file', '')
        self.frame = p('frame_id', 'map')
        self.base = p('base_frame', 'base_footprint')
        self.laps = int(p('laps', 1))
        self.seg_m = float(p('segment_length', 2.5))
        self.overlap_m = float(p('overlap_length', 0.4))
        self.handoff_m = float(p('handoff_m', 0.6))
        self.max_start_offset = float(p('max_start_offset', 0.30))
        self.controller_id = p('controller_id', 'FollowPath')
        self.goal_checker_id = p('goal_checker_id', 'general_goal_checker')
        self.publish_initial_pose = bool(p('publish_initial_pose', False))
        self.initial_pose_index = int(p('initial_pose_index', 0))
        self.initial_pose_lateral = float(p('initial_pose_lateral', 0.0))   # 경로점 좌측 + 횡 오프셋 (sim 나란히 그리드)
        self.auto_start = bool(p('auto_start', True))
        self.max_retries = int(p('max_retries', 5))
        self.retry_delay = float(p('retry_delay', 2.0))
        self.status_period = float(p('status_period', 0.5))
        lane_blend_m = float(p('lane_blend_m', 0.4))
        self.finish_index = int(p('finish_index', -1))
        self.grid_tol_m = float(p('grid_tol_m', 0.5))
        self.runoff_m = float(p('runoff_m', 0.0))

        data = json.load(open(path_file))
        if data.get('frame_id', 'map') != self.frame or not data.get('closed', False):
            raise RuntimeError(f'path frame/closed mismatch: {data.get("frame_id")} closed={data.get("closed")}')
        self.pts = [tuple(x) for x in data['points']]
        step = sum(math.dist(self.pts[i][:2], self.pts[(i + 1) % len(self.pts)][:2])
                   for i in range(len(self.pts))) / len(self.pts)
        self.seg_pts = max(5, int(round(self.seg_m / step)))
        self.overlap_pts = max(1, int(round(self.overlap_m / step)))
        self.map_id = data.get('map_id', '?')
        n = len(self.pts); lanes = data.get('lanes')
        self.center = [tuple(c) for c in lanes['center']] if lanes else None
        self.lane_off = {k: list(v) for k, v in lanes.items() if k != 'center'} if lanes else None   # main, pass, atk, def ...
        self.off_from = self.off_to = self.lane_off['main'] if lanes else None
        self.t0 = 0; self.blend_pts = max(2, int(round(lane_blend_m / step)))
        self.lane, self.speed = 'main', None
        self.dodge = None   # 사람 회피 구간 (u 중심, 중심선 기준 절대 오프셋, 유지 반폭 pts, 전이 pts) — 레이스 브레인

        ns = f'/{self.robot_id}/gp'
        self.status_pub = self.create_publisher(String, f'{ns}/nav/status', 10)
        self.path_pub = self.create_publisher(Path, f'{ns}/nav/segment', 1)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.client = ActionClient(self, FollowPath, p('action_name', 'follow_path'))
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.state, self.cur, self.k, self.progress, self.end = 'WAIT_TF', [], -1, 0, 0
        self.handoff_pts = max(2, int(round(self.handoff_m / step)))
        self.goal_seq = 0; self.latest_seq = None; self.remaining = None; self.goal_handle = None
        self.init_sent = False; self.retries = 0; self.retry_at = None; self.xy = None
        self.step = step; self.finish = None; self.line0 = None; self.t_go = None; self.cross = []
        self.create_service(Trigger, f'{ns}/nav/start', self.on_start)
        self.create_timer(0.1, self.tick)
        self.create_timer(self.status_period, self.heartbeat_status)
        self.create_subscription(String, f'{ns}/nav/mode', self.on_mode, 10)
        self.params = AsyncParameterClient(self, p('controller_name', 'controller_server'))
        self.get_logger().info(f'path {path_file} map_id={self.map_id} pts={len(self.pts)} step={step:.3f} m '
                               f'seg={self.seg_pts} pts overlap={self.overlap_pts} laps={self.laps}')

    # ------------------------------------------------------------------
    def status(self, msg, **kw):
        d = {'state': self.state, 'segment': self.k + 1, 'progress': self.progress, 'end': self.end, 'msg': msg}
        d.update(kw)
        self.status_pub.publish(String(data=json.dumps(d)))
        self.get_logger().info(f'[{self.state}] seg {self.k + 1} progress {self.progress}/{self.end} {msg}')

    def on_start(self, req, res):
        res.success = self.state in ('WAIT_TF', 'READY') and not self.auto_start
        if res.success:
            self.auto_start = True
        res.message = f'state={self.state}' + (' -> start' if res.success else '')
        self.get_logger().info(f'start request: {res.message}')
        return res

    def heartbeat_status(self):
        if self.xy is None:
            return
        d = {'state': self.state, 'segment': self.k + 1, 'progress': self.progress, 'end': self.end,
             'n': len(self.pts), 'x': round(self.xy[0], 3), 'y': round(self.xy[1], 3), 'retries': self.retries, 'lane': self.lane, 'speed': self.speed, 'msg': 'tick'}
        d.update(self.race_info())
        self.status_pub.publish(String(data=json.dumps(d)))

    # ---- 공통 결승선 ------------------------------------------------------
    def race_info(self):
        if self.finish is None:
            return {}
        laps_done = max(0, len(self.cross) - 1)
        lt = [round(b - a, 2) for a, b in zip(self.cross, self.cross[1:])]
        fin = laps_done >= self.laps
        return {'laps_done': laps_done, 'lap_times': lt, 'finished': fin, 'finish': self.finish, 'laps_target': self.laps,
                'finish_time': round(self.cross[self.laps] - self.t_go, 2) if fin else None}

    def set_runoff(self, m):
        self.runoff_m = max(0.0, float(m))
        if self.finish is None or self.state in ('DONE', 'FAILED', 'REFUSED'):
            return
        new_end = max(self.finish + int(round(self.runoff_m / self.step)), self.progress + 2)
        if new_end != self.end:
            self.end = new_end
            if self.state == 'RUNNING':
                self.send()

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- 차선 / 속도 (S09) -------------------------------------------------
    def offset_base(self, u):
        n = len(self.pts); t = min(1.0, max(0.0, (u - self.t0) / self.blend_pts)); t = t * t * (3 - 2 * t)
        a, b = self.off_from[u % n], self.off_to[u % n]
        return a + (b - a) * t

    def offset(self, u):
        o = self.offset_base(u)
        if self.dodge is None:
            return o
        uc, off, half, ramp = self.dodge; d = abs(u - uc)
        w = 1.0 if d <= half else max(0.0, 1.0 - (d - half) / ramp)
        w = w * w * (3 - 2 * w)
        return o + (off - o) * w

    def point_xy(self, u):
        n = len(self.pts)
        if self.center is None:
            return self.pts[u % n][:2]
        cx, cy, cw = self.center[u % n]; o = self.offset(u)
        return cx - o * math.sin(cw), cy + o * math.cos(cw)

    def point(self, u):
        if self.center is None:
            return self.pts[u % len(self.pts)]
        (x0, y0), (x, y), (x1, y1) = self.point_xy(u - 1), self.point_xy(u), self.point_xy(u + 1)
        return x, y, math.atan2(y1 - y0, x1 - x0)

    def on_mode(self, msg):
        d = json.loads(msg.data); resend = False
        if d.get('finish_next') and self.finish is not None and self.line0 is not None and not self.race_info().get('finished'):
            n = len(self.pts); laps = max(1, len(self.cross))   # 체커: 다음 결승선 통과가 결승
            if laps < self.laps:
                self.laps = laps; self.finish = self.line0 + laps * n
                self.end = max(self.finish + int(round(self.runoff_m / self.step)), self.progress + 2)
                self.status(f'checkered -> finish at next line (laps {laps})', **self.race_info())
                if self.state == 'RUNNING':
                    self.send()
        if 'laps' in d and self.finish is not None and self.line0 is not None and not self.race_info().get('finished'):
            n = len(self.pts); self.laps = max(1, int(d['laps']))   # 목표 랩 재설정 (잘못된 체커 취소 등)
            self.finish = self.line0 + self.laps * n
            self.end = max(self.finish + int(round(self.runoff_m / self.step)), self.progress + 2)
            self.status(f'laps -> {self.laps}', **self.race_info())
            if self.state == 'RUNNING':
                self.send()
        if d.get('finish_here') and self.finish is not None and self.progress >= self.finish and self.state in ('RUNNING', 'HOLD', 'WAIT_RETRY'):
            self.cancel_goal(); self.state = 'DONE'; self.status('finish_here (결승 후 막힘, 제자리 종료)', **self.race_info())   # 레이스 브레인용
            return
        if 'runoff' in d:
            self.set_runoff(d['runoff'])
        if 'dodge' in d:   # {"u": 진행 인덱스, "off": 중심선 기준 m, "half_m": 유지 반길이, "ramp_m": 전이 길이} 또는 null
            dg = d['dodge']
            new = None if not dg else (int(dg['u']), float(dg['off']), max(1, int(round(dg.get('half_m', 0.15) / self.step))),
                                       max(2, int(round(dg.get('ramp_m', 0.45) / self.step))))
            if new != self.dodge:
                self.dodge = new; resend = True
                self.get_logger().info(f'dodge {new}')
        lane = d.get('lane', self.lane)
        if lane != self.lane and self.lane_off is not None and lane in self.lane_off:
            n = len(self.pts); base = self.progress
            frozen = [0.0] * n
            for u in range(base, base + n):
                frozen[u % n] = self.offset_base(u)
            self.off_from, self.off_to, self.t0 = frozen, self.lane_off[lane], base + 1
            if self.state in ('WAIT_TF', 'READY'):   # 출발 전 차선 지정(나란히 그리드): blend 없이 즉시 그 차선에서 출발
                self.off_from = self.lane_off[lane]
            self.lane = lane; resend = True
        sp = d.get('speed')
        if sp is not None and sp != self.speed:
            self.speed = float(sp)
            if self.speed <= 0:
                if self.state == 'RUNNING':
                    self.state = 'HOLD'; self.cancel_goal(); self.status('hold')
                resend = False
            else:
                self.params.set_parameters([Parameter('FollowPath.desired_linear_vel', Parameter.Type.DOUBLE, self.speed)])
                if self.state == 'HOLD':
                    self.state = 'RUNNING'; resend = True
        if resend and self.state == 'RUNNING':
            self.send()
        self.get_logger().info(f'mode lane={self.lane} speed={self.speed} state={self.state}')

    def cancel_goal(self):
        self.latest_seq = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform(self.frame, self.base, Time()).transform.translation
            return t.x, t.y
        except Exception:
            return None

    def tick(self):
        if self.publish_initial_pose and not self.init_sent and self.init_pub.get_subscription_count() > 0:
            x, y, w = self.pts[self.initial_pose_index % len(self.pts)]
            x, y = x - self.initial_pose_lateral * math.sin(w), y + self.initial_pose_lateral * math.cos(w)
            m = PoseWithCovarianceStamped(); m.header.frame_id = self.frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
             m.pose.pose.orientation.z, m.pose.pose.orientation.w) = yaw_to_q(w)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.01; m.pose.covariance[35] = 0.03
            self.init_pub.publish(m); self.init_sent = True
            self.get_logger().info(f'initialpose -> path[{self.initial_pose_index}] ({x:.2f}, {y:.2f}, {math.degrees(w):.0f} deg)')
        if self.state == 'WAIT_TF':
            xy = self.xy = self.robot_xy()
            if xy is None or not self.client.server_is_ready():
                return
            i, off = nearest_index(self.pts, xy)
            if off > self.max_start_offset:
                self.state = 'REFUSED'
                self.status(f'robot {off:.2f} m from path > {self.max_start_offset}', robot=xy)
                return
            n = len(self.pts)
            if self.finish_index >= 0:
                tol = int(round(self.grid_tol_m / self.step))
                self.line0 = i - tol + ((self.finish_index - (i - tol)) % n)   # 출발 후 처음 지나는(또는 이미 위의) 선
                self.finish = self.line0 + self.laps * n
                self.progress, self.end = i, self.finish + int(round(self.runoff_m / self.step))
            else:
                self.progress, self.end = i, i + self.laps * n
            self.state = 'READY'
            self.status(f'start index {i}, offset {off:.3f} m', start=i)
        if self.state == 'READY' and self.auto_start:
            self.state = 'RUNNING'; self.t_go = self.now_s()
            if self.line0 is not None and self.progress >= self.line0:
                self.cross.append(self.t_go)
            self.send()
        elif self.state == 'READY':
            self.xy = self.robot_xy() or self.xy
        elif self.state == 'WAIT_RETRY':
            if self.get_clock().now().nanoseconds * 1e-9 >= self.retry_at:
                self.state = 'RUNNING'; self.send()
        elif self.state in ('RUNNING', 'HOLD'):
            xy = self.robot_xy()
            if xy is None:
                return
            self.xy = xy
            self.progress, err = track_progress(self.pts, xy, self.progress)
            if self.line0 is not None and self.t_go is not None:
                while len(self.cross) <= self.laps and self.progress >= self.line0 + len(self.cross) * len(self.pts):
                    self.cross.append(self.now_s())
                    r = self.race_info()
                    self.status('FINISH' if r['finished'] else f'line crossed, laps_done {r["laps_done"]}', **r)
            if self.state == 'HOLD':
                return
            if err > self.max_start_offset * 2:
                self.get_logger().warn(f'robot {err:.2f} m off path', throttle_duration_sec=2.0)
            if self.cur[-1] < self.end and self.cur[-1] - self.progress <= self.handoff_pts:
                self.send()

    def send(self):
        self.k += 1; self.remaining = None
        idx = self.cur = next_segment(self.progress, self.end, self.seg_pts)
        path = Path(); path.header.frame_id = self.frame; path.header.stamp = self.get_clock().now().to_msg()
        for j in idx:
            x, y, w = self.point(j)
            ps = PoseStamped(); ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            (ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w) = yaw_to_q(w)
            path.poses.append(ps)
        self.path_pub.publish(path)
        goal = FollowPath.Goal(); goal.path = path
        goal.controller_id = self.controller_id; goal.goal_checker_id = self.goal_checker_id
        self.goal_seq += 1; seq = self.goal_seq; self.latest_seq = seq
        fut = self.client.send_goal_async(goal, feedback_callback=lambda fb, s=seq: self.on_feedback(s, fb))
        fut.add_done_callback(lambda f, s=seq: self.on_accepted(s, f))
        self.status(f'send {len(idx)} pts ({idx[0] % len(self.pts)}..{idx[-1] % len(self.pts)})')

    def on_accepted(self, seq, fut):
        h = fut.result()
        if seq != self.latest_seq:
            return
        if not h.accepted:
            self.state = 'FAILED'; self.status('goal rejected'); return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda f, s=seq: self.on_result(s, f))

    def on_feedback(self, seq, fb):
        if seq == self.latest_seq:
            self.remaining = fb.feedback.distance_to_goal

    def on_result(self, seq, fut):
        if seq is None or seq != self.latest_seq or self.state != 'RUNNING':
            return  # 선점된 이전 goal의 결과
        status = fut.result().status
        if status == 4 and self.cur[-1] == self.end:   # GoalStatus.STATUS_SUCCEEDED
            self.state = 'DONE'; self.status('lap complete', **self.race_info())
        elif status == 4:
            self.progress = max(self.progress, self.cur[-1] - 2)
            self.send()    # handoff 전에 성공한 경우 (짧은 구간)
        elif self.retries < self.max_retries:
            self.retries += 1; self.state = 'WAIT_RETRY'
            self.retry_at = self.get_clock().now().nanoseconds * 1e-9 + self.retry_delay
            self.status(f'goal ended with status {status}, retry {self.retries}/{self.max_retries} in {self.retry_delay}s')
        else:
            self.state = 'FAILED'; self.status(f'goal ended with status {status}')

    def cancel(self):
        if self.goal_handle is not None and self.state == 'RUNNING':
            self.goal_handle.cancel_goal_async()


def main(args=None):
    rclpy.init(args=args)
    node = LapFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.cancel()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
