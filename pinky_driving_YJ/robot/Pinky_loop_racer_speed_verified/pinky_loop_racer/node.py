import json,math,time,threading,collections,bisect
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String,Bool
from .ros_support import parameters,sensor_qos,latch,fresh,scan_data,odom_pose,velocity,ros_now
from .sensing import Observation
from .planning import Planner,heading_guard
from .experience import Experience,LineExperience
from .recovery import PivotRecovery
from .odometry import LocalOdometry
from .lap_observer import LapObserver,LapWriter,MarkerLapObserver
from .gate import MarkerGate
from .race_rules import race_cap
from .solo import SoloDriver,DrsZone,is_corner,drs_eligible
from .match_hold import MatchHold
from .geometry import wrap,relative
from pathlib import Path

def overtake_room(obs,cfg):
    """True when two robots fit side by side here: wall+robot+gap+robot+wall."""
    try:left,right=obs.lateral_free()
    except Exception:return False
    return bool(left+right>=2*cfg.width+cfg.robot_gap+2*cfg.clearance)

class Racer(Node):
    def __init__(self):
        super().__init__('loop_racer');self.cfg=parameters(self)
        self.scan=self.odom=None;self.scan_rx=self.odom_rx=0.;self.vision={};self.vision_rx=0.;self.race_limit=None;self.race_limit_rx=0.;self.overruns=0;self.lap_work_end=-1e9;self.start_set=False
        self.lap_writer=LapWriter(Path(self.cfg.memory_dir).expanduser()/'integrated'/'laps')
        self.marker_mode=self.cfg.lap_source=='marker'
        self.gate=MarkerGate(self.cfg);self.odom_history=collections.deque(maxlen=60);self.marker_msg={}
        self.armed=False;self.memory=(MarkerLapObserver if self.marker_mode else LapObserver)(self.cfg,self.lap_writer);self.local=LocalOdometry();self.planner=Planner(self.cfg)
        self.experience=(LineExperience if self.cfg.line_learning else Experience)(self.cfg)
        self.recovery=PivotRecovery(self.cfg)
        self.grid_hold=False;self.drs_over=False;self.drs_seen_t=None;self.drs_pre_done=False;self.match_hold=MatchHold()
        self.last_stamp=None;self.pose=np.zeros(3);self.odom_fault=False;self.last_log=''
        self.candidate=self.create_publisher(TwistStamped,'loop/candidate',1)
        self.status=self.create_publisher(String,'loop/status',1)
        self.events=self.create_publisher(String,'loop/lap',latch())
        self.lap_state=self.create_publisher(String,'loop/lap_state',latch())
        self.create_subscription(LaserScan,self.cfg.scan_topic,self.scan_cb,sensor_qos())
        self.create_subscription(Odometry,self.cfg.odom_topic,self.odom_cb,sensor_qos())
        self.create_subscription(String,'loop/vision',self.vision_cb,1)
        self.create_subscription(String,'loop/motor_status',self.motor_cb,1)
        self.create_subscription(Bool,'loop/armed',self.armed_cb,latch())
        if self.marker_mode:self.create_subscription(String,'loop/markers',self.markers_cb,1)
        self.create_subscription(String,'race/limit',self.race_limit_cb,1)
        # Solo race: the other team's robot is tracked from our own lidar (no communication).
        # Opponent tracking (lidar) + follow / overtake / 5 cm gap: solo race and two-robot race (--race).
        self.coop=bool(self.cfg.race_limit_required and not self.cfg.solo)
        self.solo=SoloDriver(self.cfg) if (self.cfg.solo or self.coop) else None;self.drs=DrsZone(self.cfg);self.finish_start=None;self.finish_stopped=False;self.corner=False;self.opp_hints=[];self.opp_hint_rx=0.
        if self.solo is not None:self.create_subscription(String,'vision/opponent',self.opponent_cb,1)
        self.create_timer(1/self.cfg.planner_hz,self.tick)
    def motor_cb(self,m):
        try:
            status=json.loads(m.data)
            if self.armed and status.get('reason') not in ('DRIVING','DISARMED'):
                self.experience.interrupt('MOTOR_'+status.get('reason','UNKNOWN'))
        except (ValueError,TypeError):pass
    def scan_cb(self,m):self.scan=m;self.scan_rx=time.monotonic()
    def odom_cb(self,m):
        self.odom=m;self.odom_rx=time.monotonic()
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if self.odom_history and t<self.odom_history[-1][0]-.5:
            # Clock/bringup restart: old history would make pose_at() fail forever.
            self.odom_history.clear();self.get_logger().warn('odom stamp jumped back; pose history cleared')
        if not self.odom_history or t>self.odom_history[-1][0]:self.odom_history.append((t,odom_pose(m)))
    def pose_at(self,t):
        """Wheel-odometry pose at time t (linear interpolation), None if outside the buffer."""
        h=self.odom_history
        if len(h)<2 or not h[0][0]<=t<=h[-1][0]+.05:return None
        if t>=h[-1][0]:return h[-1][1]
        i=bisect.bisect_left([x[0] for x in h],t);(t0,p0),(t1,p1)=h[i-1],h[i]
        f=(t-t0)/max(t1-t0,1e-9);p=p0+f*(p1-p0);p[2]=p0[2]+f*wrap(p1[2]-p0[2])
        return p
    def markers_cb(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        if not isinstance(d,dict):return
        self.marker_msg=d
        if not d.get('ok'):
            if d.get('reason')=='MARKER_DETECTOR_UNAVAILABLE':
                self.get_logger().error('marker detector unavailable (cv2.aruco): laps will never start: '+str(d.get('error')),throttle_duration_sec=10.)
            return
        try:pose=self.pose_at(float(d.get('stamp',0.)))
        except (TypeError,ValueError):return
        if pose is None:return
        for item in d.get('markers',[]) or []:
            try:
                if isinstance(item,dict) and 'base' in item:self.gate.observe(int(item['id']),item['base'],pose,time.monotonic())
            except (KeyError,TypeError,ValueError):continue
    def vision_cb(self,m):
        try:d=json.loads(m.data)
        except ValueError:d=None
        if isinstance(d,dict):self.vision=d;self.vision_rx=time.monotonic()
        else:self.vision={}
    def race_limit_cb(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        if isinstance(d,dict):self.race_limit=d;self.race_limit_rx=time.monotonic()
    def opponent_cb(self,m):
        """Optional PC YOLO+lidar result: confirms a lidar track as the opponent sooner."""
        try:d=json.loads(m.data)
        except ValueError:return
        if not isinstance(d,dict):return
        hints=[]
        for o in d.get('opponents') or []:
            try:
                if isinstance(o,dict) and o.get('range_valid') and float(o.get('confidence',0))>=.5:
                    x,y=float(o['forward']),float(o['lateral'])
                    if math.isfinite(x) and math.isfinite(y):hints.append((x,y))
            except (KeyError,TypeError,ValueError):continue
        self.opp_hints=hints;self.opp_hint_rx=time.monotonic()
    def armed_cb(self,m):
        if m.data!=self.armed:
            if self.solo is not None:self.solo.reset();self.drs.reset();self.drs_seen_t=None;self.drs_pre_done=False
            self.memory.invalidate('PAUSED_OR_STOPPED')
            self.planner.last=(0.,0.);self.recovery.reset()
            if m.data:
                self.odom_fault=False;self.experience.start();self.grid_hold=False
            else:self.experience.interrupt("STOP")
        self.armed=m.data
    def arc_to_line(self,matched):
        """Learned path left to the start line [m] (the reference lap ends at the line), or None."""
        e=self.experience
        if not matched or e.data is None or getattr(e,'index',None) is None:return None
        rows=e.data['records']
        if getattr(self,'_arc_rows',None) is not rows:
            c=[0.]
            for a,b in zip(rows,rows[1:]):c.append(c[-1]+math.dist(a['pose'][:2],b['pose'][:2]))
            self._arc_rows,self._arc_cum=rows,c
        k=min(max(int(e.index),0),len(rows)-1)
        return self._arc_cum[-1]-self._arc_cum[k]
    def bend(self,matched):
        """Bend ahead for the DRS zone end. With a learned lap: its path only (the lidar route
        also bends around an opponent we are passing, which must not end DRS). Without one:
        the planner's route preview."""
        return self.bend_ahead(True) if matched else bool(self.corner)
    def bend_ahead(self,matched):
        """True when the learned lap path turns by more than drs_bend_rad within the next
        drs_bend_lookahead_m (braking room 0.25 -> 0.15 m/s is ~0.1 m). False without a match."""
        e=self.experience
        if not matched or e.data is None:return False
        rows=e.data['records'];n=len(rows);k=e.index;arc=0.;turn=0.
        for _ in range(min(n,120)):
            j=(k+1)%n;arc+=math.dist(rows[k]['pose'][:2],rows[j]['pose'][:2])
            # Net heading change (field test 11-27): the old sum of |steps| added up the small
            # wiggles of the recorded path and ended DRS ~1 m into a longer straight.
            turn+=wrap(rows[j]['pose'][2]-rows[k]['pose'][2]);k=j
            if abs(turn)>self.cfg.drs_bend_rad:return True
            if arc>self.cfg.drs_bend_lookahead_m:break
        return False
    def line_approach(self,obs):
        """Start ON the line: re-match the walls against the grid scan in the last 0.35 m before
        the line on every lap, so the crossing (lap time, DRS start) is where the robot started
        and not where drifted odometry puts it (field test 11-27). ~50 ms every 3rd cycle."""
        if self.gate.mode!='start' or getattr(obs,'hits',None) is None:return
        g=self.gate.pose();rel=relative(odom_pose(self.odom),g);togo=-float(rel[0])
        if not (0.<togo<.35 and abs(rel[1])<(self.gate.half_width or .3)+.1 and abs(wrap(rel[2]))<1.):return
        self.approach_tries=getattr(self,'approach_tries',0)+1
        if self.approach_tries%3==0:self.gate.relocalize(obs.hits,odom_pose(self.odom))
    def grid_cap(self,obs):
        """Practice run: after practice_laps timed laps, slow down on the approach and stop
        grid_stop_m before the marker line (the start line). None = no limit, 0 = hold."""
        cfg=self.cfg
        if self.grid_hold:return 0.
        if int(cfg.practice_laps)<=0 or not self.marker_mode or self.memory.laps<int(cfg.practice_laps):return None
        g=self.gate.pose()
        if g is None:return None
        travelled=self.memory.status().get('travelled_m') or 0.
        if travelled<1.:return None            # just crossed the line that completed the last lap
        rel=relative(odom_pose(self.odom),g)   # gate frame: x along the driving direction
        half=self.gate.half_width or .3
        togo=-cfg.grid_stop_m-float(rel[0])     # distance left to the grid position
        if not (-.05<togo<.8 and abs(rel[1])<half+.1 and abs(wrap(rel[2]))<1.):return None
        self.grid_tries=getattr(self,'grid_tries',0)+1
        if self.gate.mode=='start' and togo<.35 and self.grid_tries%3==0 and obs is not None and getattr(obs,'hits',None) is not None:
            # Odometry drifts over the laps: re-match the walls against the grid scan on the approach.
            g2=self.gate.relocalize(obs.hits,odom_pose(self.odom))
            if g2 is not None:
                rel=relative(odom_pose(self.odom),g2);togo=-cfg.grid_stop_m-float(rel[0])
                if not (togo<.8 and abs(rel[1])<half+.1 and abs(wrap(rel[2]))<1.):return None
                # (the scan says we are already past the grid spot: stop here rather than drive a lap)
        if togo<=.01:
            self.grid_hold=True;self.get_logger().info(f'practice done ({self.memory.laps} laps): grid stop {cfg.grid_stop_m:.2f} m before the line')
            return 0.
        return max(.03,min(cfg.base_speed,.03+.3*togo))
    def publish(self,v,w,reason,**extra):
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_footprint'
        msg.twist.linear.x=float(v);msg.twist.angular.z=float(w);self.candidate.publish(msg)
        payload=dict(reason=reason,armed=self.armed,target_speed=round(v,3),target_omega=round(w,3),
                     laps=self.memory.laps,pose=self.pose.tolist(),lap_status=dict(self.memory.status(),following_saved_path=self.experience.status=='FOLLOWING',speed_learning=self.experience.trial),**extra)
        self.status.publish(String(data=json.dumps(payload,allow_nan=False)))
        self.lap_state.publish(String(data=json.dumps(self.memory.status(),allow_nan=False)))
        if reason!=self.last_log:self.get_logger().info(json.dumps(payload));self.last_log=reason
    def tick(self):
        try:self.control()
        except Exception as exc:
            # Zero command first: the status JSON below may itself fail (e.g. NaN).
            try:
                msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_footprint'
                self.candidate.publish(msg)
            except Exception:pass
            self.get_logger().error('control error: '+repr(exc),throttle_duration_sec=2.)
            try:
                self.experience.interrupt('CONTROL_ERROR');self.memory.invalidate('CONTROL_ERROR');self.publish(0.,0.,'CONTROL_ERROR',error=str(exc))
            except Exception as exc2:self.get_logger().error('status publish failed: '+repr(exc2),throttle_duration_sec=2.)
    def control(self):
        now=time.monotonic();cfg=self.cfg
        # Our own lap-end work (lap save, line update, gate relocalisation) can block the
        # executor for a few hundred ms on the Pi. A sensor gap right after it is ours,
        # not a sensor fault: hold the robot but keep the lap that just started.
        own_gap=now-self.lap_work_end<cfg.scan_timeout+.6
        if not fresh(self,self.scan,self.scan_rx,cfg.scan_timeout):
            if own_gap:return self.publish(*self.planner.last,'LAP_END_CONTINUE')   # guard re-checks it with live scans
            self.experience.interrupt('SCAN_TIMEOUT');self.memory.invalidate('SCAN_TIMEOUT')
            return self.publish(0.,0.,'WAIT_FRESH_SCAN')
        if not fresh(self,self.odom,self.odom_rx,cfg.odom_timeout):
            if own_gap:return self.publish(*self.planner.last,'LAP_END_CONTINUE')
            self.experience.interrupt('ODOM_TIMEOUT');self.memory.invalidate('ODOM_TIMEOUT')
            return self.publish(0.,0.,'WAIT_FRESH_ODOM')
        measured=velocity(self.odom)
        if not np.all(np.isfinite(measured)):return self.publish(0.,0.,'INVALID_ODOM')
        scan=scan_data(self.scan);age=max(0.,ros_now(self)-scan.stamp)
        obs=Observation(scan,cfg,measured,age)
        odom_age=max(0.,ros_now(self)-(self.odom.header.stamp.sec+self.odom.header.stamp.nanosec*1e-9))
        # All downstream braking checks account for the older of the sensors.
        obs.age=max(obs.age,odom_age)
        if self.last_stamp!=scan.stamp:
            self.pose=self.local.update(odom_pose(self.odom),obs.hits)
            self.last_stamp=scan.stamp
            if self.local.reset_detected:self.experience.reset_alignment();self.experience.interrupt('ODOM_RESET');self.odom_fault=True;self.memory.invalidate('ODOM_RESET');self.recovery.reference_allowed=False
        if self.odom_fault:return self.publish(0.,0.,'ODOM_RESET_REARM_REQUIRED')
        camera_ok=(self.vision.get('ok') is True and now-self.vision_rx<cfg.camera_timeout
                   and -.05<=ros_now(self)-self.vision.get('stamp',0)<cfg.camera_timeout)
        desc=self.vision.get('descriptor') if camera_ok else None
        if cfg.camera_required and not camera_ok:return self.publish(0.,0.,'WAIT_CAMERA',camera=self.vision.get('reason','NO_CAMERA'))
        race=race_cap(self.race_limit,self.race_limit_rx,now,cfg)
        if race is not None and race[0]<.02:
            # Race hold (start light, red flag, finish...): stop without
            # invalidating lap timing; the speed-learning trial of this lap is dropped.
            self.experience.interrupt('RACE_HOLD');self.planner.last=(0.,0.)
            return self.publish(0.,0.,'RACE_HOLD',race_reason=race[1],speed_cap=0.)
        if race is not None and (self.race_limit or {}).get('finishing') is True:
            # Finish (solo): after the line slow down to the end of the main straight, then stop.
            p=odom_pose(self.odom)[:2]
            if self.finish_start is None:self.finish_start=p.copy()
            run=float(np.linalg.norm(p-self.finish_start))
            if self.finish_stopped or run>cfg.finish_run_m or (self.corner and run>.15):
                self.finish_stopped=True;self.planner.last=(0.,0.)
                return self.publish(0.,0.,'FINISHED_STOP',race_reason=race[1],finish_run_m=round(run,3),speed_cap=0.)
        else:self.finish_start=None;self.finish_stopped=False
        if self.armed and self.marker_mode and cfg.start_on_line and not self.start_set:
            # First arm on the grid (nose on the marker line): the line is where the nose is.
            self.start_set=self.gate.set_start(odom_pose(self.odom),cfg.front,obs.hits)
            if self.start_set:self.get_logger().info(f'start line from the grid pose: {self.gate.status()["gate"]}')
        if self.armed:self.line_approach(obs)
        grid_cap=self.grid_cap(obs)
        if grid_cap is not None and grid_cap<.02:
            self.planner.last=(0.,0.)
            return self.publish(0.,0.,'GRID_STOP',practice_laps=self.memory.laps,speed_cap=0.)
        fingerprint=obs.fingerprint()
        guide,learned_cap,matched=self.experience.target(odom_pose(self.odom),obs.fingerprint(n=72),scan.stamp)
        cap=learned_cap if matched else cfg.first_lap_speed
        guide,cap,held=self.match_hold.update(matched,guide,cap,odom_pose(self.odom),scan.stamp)
        if not camera_ok:cap=min(cap,cfg.no_camera_speed)
        if camera_ok and self.vision.get('looming'):cap=min(cap,.06)
        drs_flag=race is not None and race[2]
        if race is not None:cap=min(cap,race[0])
        if grid_cap is not None:cap=min(cap,grid_cap)
        # Appearance/scan matching failure drops the learned speed, not base driving.
        weight=self.cfg.line_weight if ((matched or held) and self.cfg.line_learning) else .2
        lateral=obs.lateral_free();solo=None
        if self.solo is not None and not self.coop:
            # Solo DRS: only inside the zone (start line -> end of main straight) and only
            # if the opponent was ahead of us at the line (we are the car behind), or always
            # with --drs-alone (practice alone). Two-robot race: race_manager decides (race/limit).
            togo=self.arc_to_line(matched)
            if togo is not None and togo<cfg.drs_pre_m and not self.drs_pre_done:
                # User 11-27: DRS opens before the last corner, not at the line.
                self.drs_pre_done=True
                self.drs.pre(odom_pose(self.odom),cfg.drs_alone or drs_eligible(self.drs_seen_t,time.monotonic(),cfg.drs_detect_window_s))
            self.drs.update(odom_pose(self.odom),self.bend(matched))
            drs_flag=drs_flag and self.drs.usable()
            if drs_flag:
                # DRS straight (alone, or earned as the car behind): the DRS limit, not the
                # learned (slower) lap speeds; following the car ahead still caps it below.
                # Field 11-27: earned DRS (ZONE_BEHIND) stayed at the learned 0.144.
                # The planner still slows for a bend in its preview / short visible reach.
                cap=max(cap,min(race[0],cfg.max_speed))
                if grid_cap is not None:cap=min(cap,grid_cap)
                if not camera_ok:cap=min(cap,cfg.no_camera_speed)
                if camera_ok and self.vision.get('looming'):cap=min(cap,.06)
        if self.solo is not None and cfg.opponent_tracking:
            rl=self.race_limit or {}
            allow=True if race is None else bool(rl.get('overtake_allowed',rl.get('overtake',True)))
            hints=self.opp_hints if now-self.opp_hint_rx<=cfg.opponent_hint_timeout else ()
            corner=self.corner or obs.narrow is not None
            e=self.experience
            # Lap reference being followed -> racing-line overtake planner inside SoloDriver.
            ref=(dict(records=e.data['records'],line=e.line,k=e.last_k,local=e.last_local,index=e.index,guide=guide)
                 if matched and guide is not None and e.data is not None and getattr(e,'last_k',None) is not None else None)
            # Track in the scan-matched frame (field test 11-27): wheel-odometry heading slips in the
            # corners, which made wall ends look like a moving robot (ghost overtakes, stops).
            solo=self.solo.step(obs,self.pose,scan.stamp,measured[0],
                                cap if drs_flag else min(cap,cfg.base_speed),allow,corner,hints,ref=ref)
            if solo.drs_ok:self.drs_seen_t=time.monotonic()
            if solo.extra_hits is not None and len(solo.extra_hits):
                # Opponent keeps robot_gap (5 cm); walls keep clearance (1 cm).
                obs.hits=np.vstack((obs.hits,solo.extra_hits))
            if solo.state in ('FOLLOW','OVERTAKE','ABORT') or solo.reason=='OPPONENT_STOPPED_WAIT':
                cap=min(cap,solo.cap);self.experience.interrupt('OPPONENT_'+solo.state)
            if solo.guide is not None:guide,weight=solo.guide,solo.weight
        # Normal top speed 0.15; up to max_speed (0.25) only while DRS is active.
        if self.coop:
            # DRS zone = start line .. the first bend (user 11-26): once a bend shows up ahead
            # (learned path, or the lidar route preview) DRS is off until the next crossing.
            travelled=self.memory.status().get('travelled_m') or 0.
            if drs_flag and travelled>.15 and self.bend(matched):self.drs_over=True
            if self.drs_over:drs_flag=False
        if not drs_flag:cap=min(cap,cfg.base_speed)
        self.planner.corner_cap=cfg.drs_corner_speed if drs_flag else .14
        plan=self.planner.plan(obs,measured,cap,guide,weight)
        self.corner=is_corner(getattr(obs,'route_preview',None))
        if self.armed:
            plan=self.recovery.apply(plan,obs,measured,odom_pose(self.odom),now,
                                     lap=self.memory.first,scan=obs.fingerprint(n=72))
            # Never drive off away from the driving direction (field 11-27: avoidance + recovery
            # left the car facing a wall). Only when clearly turned away (> ~105 deg): in the
            # 30 cm corners the learned guide legitimately sits 60-90 deg to the side, and a
            # 52 deg limit pivoted the car mid-corner into an unobserved sweep and stuck it.
            track_dir=math.atan2(float(guide[1]),float(guide[0])) if ((matched or held) and guide is not None) else None
            plan=heading_guard(plan,track_dir,obs,cfg,limit=cfg.heading_guard_rad)
        if time.monotonic()-now>.16:
            # Hold this cycle; drop the lap only after 3 overruns in a row (a single
            # GC/throttle spike on the Pi should not erase lap timing).
            self.overruns+=1;self.experience.interrupt('COMPUTE_OVERRUN')
            if self.overruns>=3:self.memory.invalidate('COMPUTE_OVERRUN')
            return self.publish(0.,0.,'COMPUTE_OVERRUN',cycle_ms=round((time.monotonic()-now)*1000,1),planner_ms=round(plan.ms,1))
        self.overruns=0
        event=None
        if self.armed:
            if self.marker_mode:
                event=self.memory.update(odom_pose(self.odom),obs.fingerprint(n=72),desc,now,measured[0],plan.clearance,plan.reason,camera_ok,scan.stamp,
                                         gate=self.gate.pose(),gate_half_width=self.gate.half_width,lateral=lateral)
            else:
                event=self.memory.update(odom_pose(self.odom),obs.fingerprint(n=72),desc,now,measured[0],plan.clearance,plan.reason,camera_ok,scan.stamp)
            if plan.reason!='DRIVE':self.experience.interrupt(plan.reason)
        self.publish(plan.v,plan.w,plan.reason,clearance_m=round(plan.clearance,3),
                     planner_ms=round(plan.ms,1),cycle_ms=round((time.monotonic()-now)*1000,1),
                     candidates=plan.candidates,narrow_corridor=obs.narrow,experience=self.experience.report(),recovery=self.recovery.info,reference_matched=matched,scan_match_quality=round(self.local.quality,3),
                     camera_ok=camera_ok,camera_source=self.vision.get('source','NONE'),
                     camera_reason=self.vision.get('reason','OK' if camera_ok else 'NO_CAMERA'),
                     camera_texture=bool(desc is not None),speed_cap=round(cap,3),
                     lap_source=self.cfg.lap_source,gate=self.gate.status() if self.marker_mode else None,
                     markers_seen=[i.get('id') for i in self.marker_msg.get('markers',[])] if self.marker_mode else None,
                     camera_mount=self.marker_msg.get('mount') if self.marker_mode else None,
                     race_reason=race[1] if race is not None else None,overtake_room=bool(lateral[0]+lateral[1]>=2*cfg.width+cfg.robot_gap+2*cfg.clearance),drs=bool(drs_flag),drs_over=self.drs_over,
                     drs_zone=self.drs.reason if (self.solo is not None and not self.coop) else None,
                     solo=None if solo is None else dict(state=solo.state,reason=solo.reason,cap=round(min(solo.cap,9.),3),drs_ok=solo.drs_ok,**solo.info))
        # Lap-end work (lap save, reference update, gate re-localisation) can take a few
        # hundred ms on the Pi: send this cycle's command first so the guard is not left
        # without one at the start line (field test 11-27: ~0.5 s stop every lap).
        if event:
            t_ev=time.monotonic()
            if event.get('event') in ('LAP_START','LAP_COMPLETE'):self.drs_over=False;self.drs_pre_done=False
            if self.solo is not None and event.get('event') in ('LAP_START','LAP_COMPLETE'):
                self.drs.cross(odom_pose(self.odom),cfg.drs_alone or drs_eligible(self.drs_seen_t,t_ev,cfg.drs_detect_window_s))
            if event.get('event')=='LAP_COMPLETE':self.experience.accept(self.memory.last)
            elif event.get('event')=='LAP_START':self.experience.start()
            else:self.experience.interrupt('PARTIAL_LAP_RESET')
            if self.marker_mode and event.get('event')=='LAP_START':
                self.gate.lock();self.gate.remember_scan(obs.hits,odom_pose(self.odom))
            if self.marker_mode and event.get('event')=='LAP_COMPLETE':
                corrected=self.gate.relocalize(obs.hits,odom_pose(self.odom))
                if corrected is not None:self.memory.reanchor(corrected)
            if self.marker_mode and self.memory.started is not None:self.experience.align_to(self.memory.anchor)
            event['stamp']=round(ros_now(self),3)   # identifies this gate crossing (race_bridge / race_manager)
            self.events.publish(String(data=json.dumps(event)))
            self.get_logger().info(json.dumps(event))
            self.lap_work_end=time.monotonic()
            self.get_logger().info(f'lap-end work {(time.monotonic()-t_ev)*1000:.0f} ms')

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Racer()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.experience.close();n.lap_writer.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
