"""Photo-inspired synthetic bends, NOT a metric reconstruction of the user's track."""
from simulate import *
from pinky_loop_racer.lap_observer import LapObserver
from pinky_loop_racer.experience import Experience
import tempfile
class CurvedWorld(World):
    def __init__(self,width=.25):
        self.step=.004;self.origin=np.array([-.4,-2.]);self.grid=np.zeros((600,850),bool)
        # Single closed lane with an outer straight, deep U turns and alternating bends.
        p=np.array([[.25,.25],[2.45,.25],[2.45,-1.4],[2.05,-1.4],[2.05,-.30],[1.62,-.30],[1.62,-1.18],[1.15,-1.18],[1.15,-.30],[.70,-.30],[.70,-1.40],[.25,-1.40]])
        for _ in range(3):
            q=np.roll(p,-1,axis=0);p=np.stack((.75*p+.25*q,.25*p+.75*q),axis=1).reshape(-1,2)
        self.centerline=p
        yy,xx=np.indices(self.grid.shape);points=np.stack((xx,yy),axis=-1)*self.step+self.origin
        dist=np.full(self.grid.shape,np.inf)
        for a,b in zip(p,np.roll(p,-1,axis=0)):
            d=b-a;u=np.clip(np.sum((points-a)*d,axis=-1)/np.dot(d,d),0,1)
            dist=np.minimum(dist,np.linalg.norm(points-a-u[...,None]*d,axis=-1))
        self.grid=dist<width/2
    def free(self,p):
        idx=np.floor((p-self.origin)/self.step).astype(int)
        x,y=idx[...,0],idx[...,1];ok=(x>=0)&(x<self.grid.shape[1])&(y>=0)&(y<self.grid.shape[0])
        return ok&self.grid[np.clip(y,0,self.grid.shape[0]-1),np.clip(x,0,self.grid.shape[1]-1)]

def run_complex(width=.25,cap=.1,seed=7,max_steps=1600):
    world=CurvedWorld(width);cfg=Config();planner=Planner(cfg);recovery=PivotRecovery(cfg)
    start=np.array([1.0,.25,0.]);pose=start.copy();cmd=(0.,0.);history=[pose.copy()];rng=np.random.default_rng(seed)
    trace=[];counts={};stopped=0;collision=False;distance=0.;yaw=0.;completed=False;times=[]
    with tempfile.TemporaryDirectory() as d:
        cfg.memory_dir=d;memory=LapObserver(cfg);exp=Experience(cfg)
        for i in range(max_steps):
            history.append(pose.copy());scan=world.scan(history[max(0,len(history)-2)],cfg,rng)
            obs=Observation(scan,cfg,cmd,age=.1);fp=obs.fingerprint(72)
            guide,limit,match=exp.target(pose,fp,i)
            tick=time.perf_counter();plan=planner.plan(obs,cmd,min(cap,limit) if match else cap,guide)
            plan=recovery.apply(plan,obs,cmd,pose,i*.1,scan=fp,lap=memory.first);times.append((time.perf_counter()-tick)*1000)
            if plan.reason!='DRIVE':exp.interrupt(plan.reason)
            event=memory.update(pose,fp,None,i*.1,cmd[0],plan.clearance,plan.reason,False,i)
            if event and event['event']=='LAP_COMPLETE':exp.accept(memory.last)
            previous=pose.copy()
            for _ in range(4):
                target=slew(cmd,(plan.v,plan.w),.025,cfg)
                if not obs.check(rollout(*target,cfg,.22,horizon=.22))[0]:target=slew(cmd,(0.,0.),.025,cfg)
                cmd=target;pose=advance(pose,*cmd,.025)
                if world.collision(pose,cfg):collision=True;break
            distance+=float(np.linalg.norm(pose[:2]-previous[:2]));yaw+=math.atan2(math.sin(pose[2]-previous[2]),math.cos(pose[2]-previous[2]))
            counts[plan.reason]=counts.get(plan.reason,0)+1;trace.append([i*.1,*pose.tolist(),*cmd,plan.reason])
            completed=distance>5 and np.linalg.norm(pose[:2]-start[:2])<.12 and abs(pose[2])<.3 and yaw<-5.5
            if collision or completed:break
            stopped=stopped+1 if abs(cmd[0])+abs(cmd[1])<1e-6 else 0
            if stopped>=100:break
        exp.close()
    return dict(width=width,cap=cap,seed=seed,collision=collision,completed=bool(completed),seconds=(i+1)*.1,distance=distance,net_yaw=yaw,end=pose.tolist(),reasons=counts,trace=trace,centerline=world.centerline.tolist(),compute_ms_p95=float(np.percentile(times,95)))
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--cap',type=float,default=.1);ap.add_argument('--width',type=float,default=.25);ap.add_argument('--output',default='validation/complex25.json');args=ap.parse_args()
    r=run_complex(args.width,args.cap);Path(args.output).write_text(json.dumps(r,indent=2));print(json.dumps({k:v for k,v in r.items() if k not in ('trace','centerline')}),flush=True)
