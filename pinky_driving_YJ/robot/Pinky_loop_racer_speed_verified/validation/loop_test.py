"""Actual planner + recovery + lap observer + experience on a synthetic closed loop."""
import sys,tempfile,json,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from validation.simulate import *
from pinky_loop_racer.lap_observer import LapObserver
from pinky_loop_racer.experience import Experience

def main():
    ap=argparse.ArgumentParser();ap.add_argument("--initial",type=float,default=.18);ap.add_argument("--laps",type=int,default=6);ap.add_argument("--output",default="validation/speed_learning.json");args=ap.parse_args()
    world=World([(-.15,-.15,1.15,.15),(.85,-1.15,1.15,.15),(-.15,-1.15,1.15,-.85),(-.15,-1.15,.15,.15)])
    with tempfile.TemporaryDirectory() as folder:
        c=Config(memory_dir=folder);planner=Planner(c);recovery=PivotRecovery(c);memory=LapObserver(c);experience=Experience(c)
        pose=np.array([.2,0.,0.]);cmd=(0.,0.);events=[];reasons={};matched=0;collision=False;trace=[]
        for i in range(2200):
            obs=Observation(world.scan(pose,c),c);fp=obs.fingerprint(72)
            guide,cap,ok=experience.target(pose,fp,i);matched+=int(ok)
            p=planner.plan(obs,cmd,cap if ok else args.initial,guide)
            p=recovery.apply(p,obs,cmd,pose,i*.1,lap=memory.first,scan=fp)
            if p.reason!='DRIVE':experience.interrupt(p.reason)
            event=memory.update(pose,fp,None,i*.1,cmd[0],p.clearance,p.reason,False,i)
            if event:
                events.append(event)
                print(json.dumps(event),flush=True)
                if event['event']=='LAP_COMPLETE':
                    experience.accept(memory.last)
                    event['reference_seconds']=None if experience.data is None else experience.data['seconds']
                    event['learning']=experience.report()
                    print(json.dumps(experience.report()),flush=True)
                else:experience.interrupt('PARTIAL_RESET')
            reasons[p.reason]=reasons.get(p.reason,0)+1
            for _ in range(4):
                cmd=slew(cmd,(p.v,p.w),.025,c) if (p.v,p.w)!=(0,0) else (0.,0.)
                if not obs.check(rollout(*cmd,c,.12,horizon=.12))[0]:cmd=(0.,0.)
                pose=advance(pose,*cmd,.025)
                if world.collision(pose,c):collision=True;break
            trace.append([i*.1,*pose.tolist(),cmd[0],cmd[1],p.reason])
            if collision or memory.laps>=args.laps:break
        experience.close();saved=experience.path.exists()
        e2=Experience(c);loaded=e2.data is not None;e2.close()
        out=dict(collision=collision,laps=memory.laps,seconds=(i+1)*.1,matched_ticks=matched,reference_saved=saved,reference_reloaded=loaded,events=events,reasons=reasons,experience=experience.report(),lap_status=memory.status(),trace=trace)
        Path(args.output).write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items() if k!='trace'}),flush=True)
if __name__=='__main__':main()
