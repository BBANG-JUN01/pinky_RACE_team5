"""Bounded in-place recovery. Uses current visibility, recent direction and a saved lap."""
import math,time
from collections import deque
import numpy as np
from .geometry import wrap,transform,compose,inverse
from .planning import Plan,visible_reach
from .sensing import rollout
from .lap_observer import LapObserver

class PivotRecovery:
    def __init__(self,cfg):
        self.cfg=cfg;self.history=deque();self.reference_allowed=True;self.reset()
    def reset(self):
        self.active=False;self.since=None;self.blocked_since=None;self.anchor=None
        self.target_yaw=None;self.rotation=0.;self.previous_yaw=None;self.search_index=0;self.locked=False
        self.info=dict(phase='NORMAL',reference_used=False)
    def observe(self,pose):
        pose=np.asarray(pose,float)
        if self.history:
            distance=float(np.linalg.norm(pose[:2]-self.history[-1][:2]))
            if distance>.30:
                self.history.clear();self.reference_allowed=False;self.reset()
            elif distance<.015:return
        self.history.append(pose.copy())
        arc=0.;rows=list(self.history)
        for i in range(len(rows)-1,0,-1):
            arc+=float(np.linalg.norm(rows[i][:2]-rows[i-1][:2]))
            if arc>1.8:
                for _ in range(i):self.history.popleft()
                break
    def reverses(self,path,pose):
        if len(self.history)<5:return False
        path=np.asarray(path);moved=np.linalg.norm(path[:,:2],axis=1)>.025
        if not moved.any():return False
        rows=np.array(self.history);a=rows[:-1,:2];d=np.diff(rows[:,:2],axis=0)
        lengths=np.linalg.norm(d,axis=1);keep=lengths>.01
        a,d,lengths=a[keep],d[keep],lengths[keep]
        if not len(lengths):return False
        world=transform(path[moved,:2],pose)
        delta=world[:,None,:]-a[None,:,:]
        u=np.clip(np.sum(delta*d[None,:,:],axis=2)/(lengths[None,:]**2),0,1)
        near=a[None,:,:]+u[:,:,None]*d[None,:,:]
        distance=np.linalg.norm(world[:,None,:]-near,axis=2)
        yaw=path[moved,2]+pose[2]
        direction=np.column_stack((np.cos(yaw),np.sin(yaw)))
        alignment=direction@(d/lengths[:,None]).T
        return bool(np.any((distance<.045)&(alignment<-.5)))
    def reference_goal(self,lap,pose,scan):
        if lap is None or not self.reference_allowed:return None
        rows=lap.get('records',[])
        if len(rows)<10:return None
        anchor=lap.get('start_pose_odom')
        if anchor is None:return None
        xy=transform(np.array([r['pose'][:2] for r in rows]),anchor)
        distances=np.linalg.norm(xy-np.asarray(pose[:2]),axis=1)
        j=int(np.argmin(distances))
        if distances[j]>.22:return None
        loss,tail=LapObserver.compare_scan(scan,rows[j]['scan'])
        # Fingerprints are body-oriented: avoid matching the opposite heading.
        expected=wrap(rows[j]['pose'][2]+anchor[2])
        heading_error=abs(wrap(expected-pose[2]))
        if heading_error>.70 or loss>.20 or tail>.45:return None
        arc=0.;k=j
        for _ in range(len(rows)):
            nxt=(k+1)%len(rows);arc+=float(np.linalg.norm(xy[nxt]-xy[k]));k=nxt
            if arc>.25:break
        return inverse(np.array([xy[k]]),pose)[0]
    def rotation_path(self,angle):
        n=max(2,math.ceil(abs(angle)/.035))
        return np.column_stack((np.zeros(n+1),np.zeros(n+1),np.linspace(0,angle,n+1)))
    def exit_path(self,angle,obs):
        rotate=self.rotation_path(angle)
        forward=rollout(.04,0.,self.cfg,self.cfg.reaction_time+obs.age,horizon=1.5)
        end=np.array([0.,0.,angle]);xy=transform(forward[:,:2],end)
        return np.vstack((rotate,np.column_stack((xy,forward[:,2]+angle))))
    def apply(self,normal,obs,measured,pose,now,lap=None,scan=None):
        pose=np.asarray(pose,float);self.observe(pose)
        start=time.monotonic()
        if self.anchor is not None and np.linalg.norm(pose[:2]-self.anchor[:2])>.12:self.reset()
        if not self.active:
            if normal.reason not in ('TURN','NO_OBSERVED_SAFE_PATH'):
                self.blocked_since=None;return normal
            if self.blocked_since is None:self.blocked_since=now
            self.info=dict(phase='VERIFY_BLOCKED',reference_used=False)
            if now-self.blocked_since<.3:return Plan(reason='RECOVERY_WAIT_STILL')
            self.active=True;self.anchor=pose.copy();self.since=now;self.previous_yaw=pose[2]
        self.rotation+=abs(wrap(pose[2]-self.previous_yaw));self.previous_yaw=pose[2]
        if now-self.since>10. or self.rotation>1.65:self.locked=True
        if self.locked:
            self.info['phase']='LIMIT_REACHED';return Plan(reason='RECOVERY_LIMIT_REACHED')
        # A small early forward motion does not reset the episode's rotation budget.
        if normal.reason=='DRIVE':
            path=rollout(normal.v,normal.w,self.cfg,self.cfg.reaction_time+obs.age,horizon=.35)
            if not self.reverses(path,pose):
                self.info['phase']='FORWARD_RESUME';return normal
        if normal.reason.startswith('BRAKING_'):
            self.info['phase']='BRAKING_BLOCKED';return normal
        if abs(measured[0])>.02 or abs(measured[1])>.15:
            # A current planned pivot may continue; translational momentum must stop.
            if self.target_yaw is None or abs(measured[0])>.02:return Plan(reason='RECOVERY_WAIT_STILL')
        reference=self.reference_goal(lap,pose,scan) if scan is not None else None
        self.info.update(reference_used=reference is not None)
        if self.target_yaw is None:
            angles=[-.35,.35,-.70,.70,-1.05,1.05,-1.40,1.40]
            best=None;checked=0;failures={}
            # Compare all bounded left/right exits before committing to a pivot.
            for _ in range(len(angles)):
                angle=angles[self.search_index % len(angles)];self.search_index+=1;checked+=1
                path=self.exit_path(angle,obs)
                ok,why,gap=obs.check(path)
                if not ok:failures[why]=failures.get(why,0)+1;continue
                if self.reverses(path,pose):failures['RECENT_ROUTE_REVERSE']=1;continue
                score=2.*visible_reach(obs,angle)-.10*abs(angle)
                if reference is not None:score-=abs(wrap(angle-math.atan2(reference[1],reference[0])))
                if best is None or score>best[0]:best=(score,angle,gap)
            self.info.update(phase='SEARCH_EXIT',rejected=failures)
            if best is not None:
                self.target_yaw=wrap(pose[2]+best[1]);self.search_index=0
            elif self.search_index>=len(angles):
                self.search_index=0
                return Plan(reason='RECOVERY_NO_OBSERVED_EXIT',candidates=checked,ms=(time.monotonic()-start)*1000)
            else:return Plan(reason='RECOVERY_SEARCHING',candidates=checked,ms=(time.monotonic()-start)*1000)
        remaining=wrap(self.target_yaw-pose[2])
        if abs(remaining)<.09:
            path=rollout(.04,0.,self.cfg,self.cfg.reaction_time+obs.age,horizon=1.0)
            ok,why,gap=obs.check(path)
            if ok and not self.reverses(path,pose):
                self.info['phase']='EXIT_FORWARD';return Plan(.04,0.,'DRIVE',gap,ms=(time.monotonic()-start)*1000)
            self.target_yaw=None;return Plan(reason='RECOVERY_RECHECK_EXIT')
        omega=float(np.clip(remaining*1.5,-.35,.35))
        path=rollout(0.,omega,self.cfg,self.cfg.reaction_time+obs.age,horizon=.25)
        ok,why,gap=obs.check(path)
        if not ok:
            self.target_yaw=None;self.info['phase']='ROTATION_BLOCKED'
            return Plan(reason='RECOVERY_ROTATION_'+why,clearance=gap)
        self.info.update(phase='PIVOT',remaining_rad=round(remaining,3),rotated_rad=round(self.rotation,3))
        return Plan(0.,omega,'RECOVERY_PIVOT',gap,ms=(time.monotonic()-start)*1000)
