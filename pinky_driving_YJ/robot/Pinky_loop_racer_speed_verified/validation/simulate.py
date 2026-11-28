"""Dependency-free 2D closed-loop audit; not ROS/Gazebo or hardware qualification."""
import sys,json,time,math,argparse
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Scan,Observation,rollout
from pinky_loop_racer.planning import Planner,slew
from pinky_loop_racer.recovery import PivotRecovery
from pinky_loop_racer.geometry import advance,transform

class World:
    def __init__(self,rects):self.rects=rects;self.blockers=[]
    def free(self,p):
        out=np.zeros(p.shape[:-1],bool)
        for x0,y0,x1,y1 in self.rects:out|=(p[...,0]>x0)&(p[...,0]<x1)&(p[...,1]>y0)&(p[...,1]<y1)
        for x0,y0,x1,y1 in self.blockers:out&=~((p[...,0]>=x0)&(p[...,0]<=x1)&(p[...,1]>=y0)&(p[...,1]<=y1))
        return out
    def scan(self,pose,cfg,seed=None):
        mount=transform(np.array([[cfg.laser_x,cfg.laser_y]]),pose)[0]
        a=np.arange(360)*2*math.pi/360-math.pi
        d=np.arange(.005,1.805,.005)
        points=mount+np.stack((np.cos(a+pose[2]+cfg.laser_yaw),np.sin(a+pose[2]+cfg.laser_yaw)),1)[:,None,:]*d[None,:,None]
        blocked=~self.free(points);idx=blocked.argmax(axis=1)
        r=np.where(blocked.any(axis=1),d[idx],np.inf)
        if seed is not None:r=r+seed.normal(0,.001,len(r))
        return Scan(r,-math.pi,2*math.pi/360,.005,3.,0.)
    def collision(self,pose,cfg):
        # Independent full rectangular footprint sampling, 2mm; no planner geometry reused.
        x=np.linspace(-cfg.rear,cfg.front,65);y=np.linspace(-cfg.width/2,cfg.width/2,57)
        xx,yy=np.meshgrid(x,y);pts=np.column_stack((xx.ravel(),yy.ravel()))
        return not self.free(transform(pts,pose)).all()

def scenarios(width):
    h=width/2
    return {
      'straight':([(-.3,-h,2.,h)],(1.3,0)),
      'left90':([(-.3,-h,1+h,h),(1-h,-h,1+h,1.4)],(1,1.0)),
      'right90':([(-.3,-h,1+h,h),(1-h,-1.4,1+h,h)],(1,-1.0)),
      'right_left_S':([(-.3,-h,.8+h,h),(.8-h,-.7-h,.8+h,h),(.8-h,-.7-h,2.,-.7+h)],(1.6,-.7)),
      'hairpin':([(-.3,-h,1+h,h),(1-h,-.6-h,1+h,h),(-.3,-.6-h,1+h,-.6+h)],(0,-.6)),
      'dead_end':([(-.3,-h,.8,h)],None),
    }

def run(name,rects,goal,width,steps,noise=False,cap=.10,age=0.,spawn_obstacle=False):
    cfg=Config();world=World(rects);planner=Planner(cfg);recovery=PivotRecovery(cfg)
    pose=np.zeros(3);cmd=(0.,0.);counts={};trace=[];times=[];collision=False;reached=False;stopped=0
    rng=np.random.default_rng(42) if noise else None
    history=[pose.copy()]
    for i in range(steps):
        if spawn_obstacle and i==30:world.blockers=[(pose[0]+.25,-width/2,pose[0]+.30,width/2)]
        history.append(pose.copy())
        sensor_pose=history[max(0,len(history)-1-round(age/.1))]
        scan=world.scan(sensor_pose,cfg,rng);obs=Observation(scan,cfg,cmd,age=age)
        t=time.perf_counter();plan=planner.plan(obs,cmd,cap)
        plan=recovery.apply(plan,obs,cmd,pose,i*.1,scan=obs.fingerprint(72))
        times.append((time.perf_counter()-t)*1000)
        counts[plan.reason]=counts.get(plan.reason,0)+1
        target=(plan.v,plan.w)
        for _ in range(4):
            shaped=slew(cmd,target,.025,cfg)
            ok=obs.check(rollout(*shaped,cfg,.12,horizon=.12))[0]
            cmd=shaped if ok else slew(cmd,(0.,0.),.025,cfg)
            pose=advance(pose,*cmd,.025)
            if world.collision(pose,cfg):collision=True;break
        trace.append([i*.1,*map(float,pose),*map(float,cmd),plan.reason])
        if collision:break
        if goal is not None and np.linalg.norm(pose[:2]-goal)<.12:reached=True;break
        stopped=stopped+1 if abs(cmd[0])+abs(cmd[1])<1e-6 else 0
        if stopped>=100:break
    result=dict(name=name,width=width,noise=noise,cap=cap,scan_delay=age,finite_braking=True,spawn_obstacle=spawn_obstacle,collision=collision,reached=reached,
      expected='safe_stop' if goal is None else 'reach_goal',safe_stop=stopped>=100,
      seconds=round((i+1)*.1,1),end=pose.tolist(),reasons=counts,
      compute_ms_p50=float(np.median(times)),compute_ms_p95=float(np.percentile(times,95)),trace=trace)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--steps',type=int,default=600);p.add_argument('--output',default='validation/results.json');p.add_argument('--noise',action='store_true');p.add_argument('--cap',type=float,default=.10);p.add_argument('--age',type=float,default=0.);args=p.parse_args()
    results=[]
    for width in (.30,.40):
        for name,(rects,goal) in scenarios(width).items():
            r=run(name,rects,goal,width,args.steps,args.noise,args.cap,args.age);results.append(r)
            print(json.dumps({k:v for k,v in r.items() if k!='trace'}),flush=True)
            Path(args.output).parent.mkdir(parents=True,exist_ok=True);Path(args.output).write_text(json.dumps(results,indent=2))
