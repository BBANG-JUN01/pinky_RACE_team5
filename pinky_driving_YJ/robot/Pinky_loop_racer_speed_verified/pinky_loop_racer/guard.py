"""Independent process: leased commands, sensor watchdog, final swept-body check,
race hold (race/limit: red flag, start light) independent of the planner."""
import json,math,time,signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,TwistStamped
from std_msgs.msg import Bool,String
from std_srvs.srv import SetBool
from .ros_support import parameters,sensor_qos,latch,fresh,scan_data,velocity,ros_now,stamp
from .sensing import Observation,rollout
from .planning import slew
from .race_rules import race_cap

class Guard(Node):
    def __init__(self):
        super().__init__('loop_motor_guard');self.cfg=parameters(self)
        # Last-resort check with a smaller wall pad than the planner (field test 11-27: with the
        # same 1 cm the guard vetoed the planner's own 1.4-1.8 cm corner arcs ~30x a run, the
        # "jerk" in corners). The planner still keeps 1 cm; the guard stops at guard_clearance.
        import dataclasses
        self.check_cfg=dataclasses.replace(self.cfg,clearance=min(self.cfg.clearance,self.cfg.guard_clearance))
        self.scan=self.odom=self.command=None;self.scan_rx=self.odom_rx=self.command_rx=0.;self.race_limit=None;self.race_limit_rx=0.
        self.enabled=False;self.previous=(0.,0.);self.last_tick=time.monotonic();self.last_report=0.;self.reason='DISARMED'
        self.pub=self.create_publisher(Twist,self.cfg.cmd_vel_topic,1)
        self.state_pub=self.create_publisher(String,'loop/motor_status',1)
        self.armed_pub=self.create_publisher(Bool,'loop/armed',latch());self.armed_pub.publish(Bool(data=False))
        self.create_subscription(LaserScan,self.cfg.scan_topic,self.scan_cb,sensor_qos())
        self.create_subscription(Odometry,self.cfg.odom_topic,self.odom_cb,sensor_qos())
        self.create_subscription(TwistStamped,'loop/candidate',self.cmd_cb,1)
        self.create_service(SetBool,'loop/run',self.run_cb)
        self.create_subscription(String,'race/limit',self.race_cb,1)
        self.create_timer(.025,self.tick)
    def scan_cb(self,m):self.scan=m;self.scan_rx=time.monotonic()
    def odom_cb(self,m):self.odom=m;self.odom_rx=time.monotonic()
    def cmd_cb(self,m):self.command=m;self.command_rx=time.monotonic()
    def race_cb(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        if isinstance(d,dict):self.race_limit=d;self.race_limit_rx=time.monotonic()
    def zero(self):self.previous=(0.,0.);self.pub.publish(Twist())
    def set_enabled(self,value):
        self.enabled=value;self.armed_pub.publish(Bool(data=value))
        if not value:self.zero()
    def fault(self):
        c=self.cfg
        if self.count_publishers(c.cmd_vel_topic)!=1:
            self.other_publishers=getattr(self,'cmd_vel_others',list)();return 'OTHER_CMD_VEL_PUBLISHER'
        self.other_publishers=[]
        if self.count_subscribers(c.cmd_vel_topic)<1:return 'NO_MOTOR_SUBSCRIBER'
        if not fresh(self,self.scan,self.scan_rx,c.scan_timeout):return 'SCAN_TIMEOUT'
        if not fresh(self,self.odom,self.odom_rx,c.odom_timeout):return 'ODOM_TIMEOUT'
        if not fresh(self,self.command,self.command_rx,c.command_timeout):return 'COMMAND_TIMEOUT'
        if not all(math.isfinite(x) for x in velocity(self.odom)):return 'INVALID_ODOM'
        v,w=self.command.twist.linear.x,self.command.twist.angular.z
        if not all(math.isfinite(x) for x in (v,w)) or not 0<=v<=c.max_speed+1e-6 or abs(w)>c.max_omega+1e-6:return 'INVALID_COMMAND'
        return ''
    def cmd_vel_others(self):
        """Names of the other nodes publishing /cmd_vel (diagnostics only)."""
        try:return sorted({i.node_name for i in self.get_publishers_info_by_topic(self.cfg.cmd_vel_topic) if i.node_name!=self.get_name()})
        except Exception:return []
    def run_cb(self,req,res):
        if not req.data:
            self.set_enabled(False);res.success=True;res.message='STOPPED';return res
        reason=self.fault()
        if reason:
            res.success=False;res.message=reason
            others=getattr(self,'other_publishers',[])
            if reason=='OTHER_CMD_VEL_PUBLISHER' and others:
                res.message+=' ('+', '.join(others)+' also publishes '+self.cfg.cmd_vel_topic+'; stop it, see: bash scripts/preflight.sh)'
            return res
        self.previous=(0.,0.);self.set_enabled(True)
        res.success=True;res.message='STARTED';return res
    def tick(self):
        start=time.monotonic();dt=start-self.last_tick;self.last_tick=start;reason='DISARMED';gap=None
        try:
            if self.enabled:
                reason=self.fault()
                race=race_cap(self.race_limit,self.race_limit_rx,start,self.cfg)
                if reason=='COMMAND_TIMEOUT' and self.command is not None and start-self.command_rx<self.cfg.command_timeout+self.cfg.command_grace:
                    # Planner late (e.g. lap-end bookkeeping on the Pi): stop, stay armed.
                    self.zero();reason='COMMAND_LATE_HOLD'
                elif reason:self.set_enabled(False)
                elif race is not None and race[0]<.02:
                    # Race stop enforced here too, so it does not depend on the planner.
                    self.zero();reason='RACE_HOLD:'+race[1]
                else:
                    measured=velocity(self.odom)
                    target=(self.command.twist.linear.x,self.command.twist.angular.z)
                    limit=race[0] if race is not None else self.cfg.base_speed
                    if race is not None and not race[2]:limit=min(limit,self.cfg.base_speed)
                    if target[0]>limit:
                        # Scale both so the arc (curvature) is kept under the speed cap
                        # (base 0.15, DRS up to max_speed 0.25).
                        k=limit/target[0];target=(limit,target[1]*k)
                    if target==(0.,0.):self.zero();reason='PLANNER_HOLD'
                    else:
                        cmd=slew(self.previous,target,dt,self.cfg)
                        age=max(0.,ros_now(self)-stamp(self.scan),ros_now(self)-stamp(self.odom))
                        obs=Observation(scan_data(self.scan),self.check_cfg,measured,ros_now(self)-stamp(self.scan))
                        horizon=self.cfg.reaction_time+age
                        # Check current momentum and shaped command independently.
                        ok,r,gap=obs.check(rollout(*measured,self.cfg,horizon,horizon),visibility=True)
                        if ok:ok,r,gap=obs.check(rollout(*cmd,self.cfg,horizon,horizon),visibility=True)
                        if not ok:self.zero();reason='GUARD_'+r
                        elif time.monotonic()-start>.08:self.zero();reason='GUARD_OVERRUN'
                        else:
                            msg=Twist();msg.linear.x,msg.angular.z=map(float,cmd)
                            self.pub.publish(msg);self.previous=cmd;reason='DRIVING'
            else:self.zero()
        except Exception as exc:
            self.set_enabled(False);reason='GUARD_ERROR:'+str(exc)
        if reason!=self.reason or start-self.last_report>.5:
            extra={}
            try:
                if self.count_publishers(self.cfg.cmd_vel_topic)!=1:extra['other_cmd_vel_publishers']=self.cmd_vel_others()
            except Exception:pass
            self.state_pub.publish(String(data=json.dumps(dict(enabled=self.enabled,reason=reason,
                    speed=self.previous[0],omega=self.previous[1],clearance_m=gap,**extra))))
            self.reason=reason;self.last_report=start
    def close(self):
        # Ignore further SIGINT/SIGTERM while sending the zero commands.
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        self.set_enabled(False)
        for _ in range(3):self.zero()

def _sigterm(*_):raise KeyboardInterrupt

def main():
    # SIGTERM (run.py timeout, kill, systemd) takes the same path as Ctrl+C: zero the motors.
    signal.signal(signal.SIGTERM,_sigterm)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Guard()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
