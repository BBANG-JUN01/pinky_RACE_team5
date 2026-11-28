"""Verified loop memory with bounded segment tuning; not neural RL or formal LMPC."""
import json,math,os,time
from pathlib import Path
import numpy as np
from .geometry import wrap,inverse
from .vision import similarity

def scan_similarity(a,b):
    a,b=np.asarray(a),np.asarray(b);valid=(a>0)&(b>0)
    if valid.sum()<28:return 1.
    return float(np.median(abs(a[valid]-b[valid])/np.maximum(.2,b[valid])))

def atomic_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(path.suffix+'.tmp')
    with tmp.open('w') as f:json.dump(value,f,allow_nan=False);f.flush();os.fsync(f.fileno())
    os.replace(tmp,path)

class LapMemory:
    def __init__(self,cfg):
        self.cfg=cfg;self.folder=Path(cfg.memory_dir).expanduser()
        self.records=[];self.best=None;self.last=None;self.index=0
        self.start=None;self.distance=0.;self.previous=None;self.started=None;self.departed=False
        self.confirmations=0;self.laps=0;self.heading_sum=0.;self.profile=None;self.validated_profile=None
        self.reference_locked=False;self.session_id=str(time.time_ns());self.failure=None
        # Saved laps are intentionally NOT auto-followed across a new odom session.
        # They remain available for inspection; each run establishes its own frame.
    def reset_lap(self,pose,scan,visual,now):
        self.records=[];self.start=dict(pose=list(pose),scan=list(scan),visual=visual)
        self.previous=np.asarray(pose);self.started=now;self.distance=0.;self.departed=False
        self.confirmations=0;self.heading_sum=0.;self.index=0;self.failure=None
    def invalidate(self,reason):
        if self.records:self.failure=reason
    def target(self,pose,scan,visual):
        if self.best is None:return None,None,False
        rows=self.best['records'];n=len(rows)
        # Ordered, heading-consistent local matching. No jump across similar lanes.
        candidates=[];arc=0.
        for off in range(min(n,20)):
            j=(self.index+off)%n
            if off:arc+=math.dist(rows[(j-1)%n]['pose'][:2],rows[j]['pose'][:2])
            if arc>.55:break
            candidates.append(j)
        if not candidates:return None,None,False
        j=min(candidates,key=lambda k:math.dist(rows[k]['pose'][:2],pose[:2]))
        row=rows[j]
        visual_match=similarity(visual,row['visual'])
        good=(math.dist(row['pose'][:2],pose[:2])<.18 and abs(wrap(row['pose'][2]-pose[2]))<.6
              and scan_similarity(scan,row['scan'])<.22
              and (visual_match is None or visual_match>.45))
        if not good:return None,None,False
        self.index=j;look=j;arc=0.
        for _ in range(n):
            nxt=(look+1)%n;arc+=math.dist(rows[look]['pose'][:2],rows[nxt]['pose'][:2]);look=nxt
            if arc>.22:break
        point=inverse(np.array([rows[look]['pose'][:2]]),pose)[0]
        cap=self.profile[j] if self.profile is not None else self.cfg.first_lap_speed
        # Feed-forward braking before a slower learned segment.
        arc=0.;k=j
        for _ in range(min(n,20)):
            if self.profile is not None:cap=min(cap,math.sqrt(self.profile[k]**2+2*self.cfg.braking*arc))
            nk=(k+1)%n;arc+=math.dist(rows[k]['pose'][:2],rows[nk]['pose'][:2]);k=nk
            if arc>.6:break
        return point,float(cap),True
    def update(self,pose,scan,visual,now,speed,clearance,reason,camera_ok):
        pose=np.asarray(pose,float)
        if self.start is None:self.reset_lap(pose,scan,visual,now)
        step=float(np.linalg.norm(pose[:2]-self.previous[:2]));turn=wrap(pose[2]-self.previous[2])
        if step>.25 or abs(turn)>.6:
            self.reset_lap(pose,scan,visual,now);return {'event':'ODOM_JUMP_RESET'}
        self.distance+=step;self.heading_sum+=turn;self.previous=pose.copy()
        self.departed |= math.dist(pose[:2],self.start['pose'][:2])>.55
        if not self.records or math.dist(pose[:2],self.records[-1]['pose'][:2])>.04 or now-self.records[-1]['t']>.5:
            self.records.append(dict(pose=pose.tolist(),scan=list(scan),visual=visual,t=float(now),
                                     speed=float(speed),clearance=float(min(clearance,5.)),reason=reason,camera_ok=bool(camera_ok)))
        near=math.dist(pose[:2],self.start['pose'][:2])<.16
        heading=abs(wrap(pose[2]-self.start['pose'][2]))<.35
        visual_match=similarity(visual,self.start['visual'])
        closure=(self.departed and self.distance>self.cfg.min_lap_distance and now-self.started>self.cfg.min_lap_seconds
                 and near and heading and self.heading_sum < -4.8 and scan_similarity(scan,self.start['scan'])<.10
                 and visual_match is not None and visual_match>.72)
        self.confirmations=self.confirmations+1 if closure else 0
        if self.confirmations<3:return None
        # Signed area + net rotation rejects a counter-clockwise traversal.
        xy=np.array([r['pose'][:2] for r in self.records]);area=.5*np.sum(xy[:,0]*np.roll(xy[:,1],-1)-xy[:,1]*np.roll(xy[:,0],-1))
        if area>=-.10:return None
        duration=now-self.started
        clean=(self.failure is None and all(r['reason']=='DRIVE' for r in self.records)
               and min(r['clearance'] for r in self.records)>self.cfg.clearance
               and all(r['camera_ok'] for r in self.records))
        lap=dict(schema=1,session=self.session_id,lap=self.laps+1,seconds=duration,length_m=self.distance,
                 clockwise_area_m2=float(area),clean=clean,failure=self.failure,records=self.records)
        self.last=lap;self.laps+=1
        atomic_json(self.folder/'last_lap.json',lap)
        atomic_json(self.folder/f'lap_{self.session_id}_{self.laps:03d}.json',lap)
        accepted=clean and (self.best is None or duration<self.best['seconds']*.995)
        if accepted:
            self.best=lap
            # Each successful reference gets segment-wise speed targets. Tight
            # clearance or strong curvature receives no upward speed adjustment.
            rows=lap['records'];caps=[];baseline=[]
            for i,row in enumerate(rows):
                nxt=rows[(i+1)%len(rows)];ds=max(.02,math.dist(row['pose'][:2],nxt['pose'][:2]))
                curvature=abs(wrap(nxt['pose'][2]-row['pose'][2]))/ds
                base=max(.04,min(self.cfg.max_speed,row['speed']))
                baseline.append(base)
                increase=self.cfg.learning_step if row['clearance']>.025 and curvature<6 else 0.
                caps.append(min(self.cfg.max_speed,base*(1+increase)))
            self.profile=np.array(caps);self.validated_profile=np.array(baseline)
            atomic_json(self.folder/'best_lap.json',lap)
            atomic_json(self.folder/'speed_profile.json',dict(session=self.session_id,speeds=caps))
        elif self.profile is not None:
            # Failed/slower trial: rollback the attempted speed increment.
            self.profile=self.validated_profile.copy()
            atomic_json(self.folder/'speed_profile.json',dict(session=self.session_id,speeds=self.profile.tolist(),rolled_back=True))
        self.reset_lap(pose,scan,visual,now)
        return dict(event='LAP_COMPLETE',lap=self.laps,seconds=duration,clean=clean,best_updated=accepted)
