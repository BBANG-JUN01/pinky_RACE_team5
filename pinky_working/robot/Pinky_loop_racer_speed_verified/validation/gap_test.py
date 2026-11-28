from simulate import *
class FineWorld(World):
 def scan(self,pose,cfg,seed=None):
    mount=transform(np.array([[cfg.laser_x,cfg.laser_y]]),pose)[0]
    a=np.arange(720)*2*math.pi/720-math.pi
    # Analytic ray-to-axis-aligned wall intersection, independent from planner geometry.
    direction=np.stack((np.cos(a+pose[2]+cfg.laser_yaw),np.sin(a+pose[2]+cfg.laser_yaw)),1)
    ranges=np.full(720,3.)
    for rect in self.rects+self.blockers:
      for axis in (0,1):
       for boundary in (rect[axis],rect[axis+2]):
        denom=direction[:,axis];safe=np.where(np.abs(denom)>1e-12,denom,np.nan)
        t=(boundary-mount[axis])/safe;other=mount[1-axis]+t*direction[:,1-axis]
        hit=(t>.001)&(other>=rect[1-axis])&(other<=rect[3-axis])
        # Union internal boundaries are not obstacles.
        beyond=mount+direction*(np.where(hit,t,0)+.0001)[:,None]
        hit&=~self.free(beyond)
        ranges=np.minimum(ranges,np.where(hit,t,3.))
    if seed is not None:ranges+=seed.normal(0,.0005,len(ranges))
    return Scan(ranges,-math.pi,2*math.pi/720,.005,3.,0.,duration=.1)

def gap(width=.15,offset=0.,angle=0.,obstacle=False,entry=False):
 c=Config();w=FineWorld([(-.4,-.20,.4,.20),(.3,-width/2,1.6,width/2)] if entry else [(-.4,-width/2,1.6,width/2)]);pose=np.array([0.,offset,angle]);p=Planner(c);r=PivotRecovery(c);cmd=(0.,0.);history=[pose.copy()];trace=[];counts={};collision=False;stop=0;reached=False
 rng=np.random.default_rng(31)
 for i in range(600):
  if obstacle and i==70:w.blockers=[(pose[0]+.20,-width/2,pose[0]+.25,width/2)]
  history.append(pose.copy());obs=Observation(w.scan(history[max(0,len(history)-2)],c,rng),c,cmd,age=.1)
  plan=p.plan(obs,cmd,.1);plan=r.apply(plan,obs,cmd,pose,i*.1,scan=obs.fingerprint(72));counts[plan.reason]=counts.get(plan.reason,0)+1
  for _ in range(4):
   candidate=slew(cmd,(plan.v,plan.w),.025,c)
   cmd=candidate if obs.check(rollout(*candidate,c,.22,horizon=.22))[0] else slew(cmd,(0,0),.025,c)
   pose=advance(pose,*cmd,.025)
   if w.collision(pose,c):collision=True;break
  trace.append([i*.1,*pose.tolist(),*cmd,plan.reason])
  reached=pose[0]>.8
  if collision or reached:break
  stop=stop+1 if abs(cmd[0])+abs(cmd[1])<1e-6 else 0
  if stop>=50:break
 return dict(width=width,offset=offset,angle=angle,obstacle=obstacle,entry=entry,collision=collision,reached=bool(reached),stopped=stop>=50,seconds=(i+1)*.1,end=pose.tolist(),reasons=counts,trace=trace)
if __name__=='__main__':
 results=[]
 for width,off,angle,obstacle in [(.15,0,0,False),(.15,.002,0,False),(.15,0,.05,False),(.15,0,0,True),(.14,0,0,False)]:
  x=gap(width,off,angle,obstacle);results.append(x);print(json.dumps({k:v for k,v in x.items() if k!='trace'}),flush=True)
  Path('validation/gap_results.json').write_text(json.dumps(results,indent=2))
