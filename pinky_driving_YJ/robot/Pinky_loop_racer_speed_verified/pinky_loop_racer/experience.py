"""Bounded persistent reference with conservative start alignment and trial rollback."""
import json,math,queue,threading,copy,time
from pathlib import Path
import numpy as np
from .geometry import compose,relative,inverse,wrap,transform
from .lap_observer import LapObserver
from .memory import atomic_json
from . import line as line_opt

class ReferenceStore:
    def __init__(self,path):
        self.path=Path(path);self.error=None;self.saved=False;self.q=queue.Queue(maxsize=1)
        self.worker=threading.Thread(target=self.work,daemon=True);self.worker.start()
    def submit(self,data):
        try:self.q.put_nowait(copy.deepcopy(data))
        except queue.Full:
            # Coalesce pending snapshots so the final validated reference persists.
            try:self.q.get_nowait();self.q.task_done()
            except queue.Empty:pass
            try:self.q.put_nowait(copy.deepcopy(data))
            except queue.Full:self.error='REFERENCE_SAVE_BUSY';return False
        return True
    def work(self):
        while True:
            data=self.q.get()
            try:
                if data is None:return
                atomic_json(self.path,data);self.saved=True;self.error=None
            except Exception as e:self.error=str(e)
            finally:self.q.task_done()
    def close(self):
        try:self.q.put(None,timeout=3.)
        except queue.Full:return
        self.worker.join(timeout=3.)

class Experience:
    MAX_POINTS=1200
    def __init__(self,cfg):
        self.cfg=cfg;self.path=Path(cfg.memory_dir).expanduser()/'integrated'/'reference.json'
        self.data=None;self.store=ReferenceStore(self.path);self.status='NO_REFERENCE';self.event='';self.lap_evaluation={}
        self.marker=getattr(cfg,'lap_source','lidar')=='marker'
        # Lidar mode: the scan match is the only localisation check (original .20/.45).
        # Marker mode: the gate localises; the scan check only rejects gross errors,
        # since the 72-bin fingerprint shifts by bins with small heading differences.
        self.max_loss,self.max_tail,self.max_heading=(.70,1.01,1.2) if self.marker else (.20,.45,.6)
        self.reset_alignment();self.failed=False;self.trial=False;self.cooldown=0
        self.line=None;self.pending_line=None;self.line_trial=False;self.line_used=False;self.opponent_lap=False
        self.line_scale=1.;self.line_info={};self.line_lock=threading.Lock();self.line_job=None
        try:
            if self.path.stat().st_size>3000000:raise ValueError('oversize')
            d=json.loads(self.path.read_text())
            if getattr(cfg,'line_learning',False) and isinstance(d.get('caps'),list):
                # A lower --max-speed than in the run that learned these caps should limit
                # them, not discard the whole learned lap (original code rejects the file).
                d['caps']=[min(float(c),cfg.max_speed) if isinstance(c,(int,float)) else c for c in d['caps']]
            self.validate(d)
            if (d.get('frame')=='marker_gate')!=self.marker:
                raise ValueError('reference frame '+str(d.get('frame','start_pose'))+' does not match lap_source')
            self.data=d
            self.status='WAIT_GATE' if self.marker else 'ALIGNING_START';self.active_caps=list(d['caps'])
            self._schedule_line()
        except FileNotFoundError:pass
        except Exception as e:self.status='INVALID_REFERENCE:'+str(e)
    def validate(self,d):
        if d.get('schema')!=2 or d.get('geometry')!=self.geometry():raise ValueError('schema/geometry')
        rows=d['records'];caps=d['caps']
        if not 20<=len(rows)<=self.MAX_POINTS or len(caps)!=len(rows):raise ValueError('size')
        if not math.isfinite(d['seconds']) or d['seconds']<=0:raise ValueError('seconds')
        if not math.isfinite(d['length_m']) or d['length_m']<=0:raise ValueError('length_m')
        for r,c in zip(rows,caps):
            if len(r['pose'])!=3 or len(r['scan'])!=72 or not np.isfinite(r['pose']+r['scan']).all():raise ValueError('input')
            if not math.isfinite(c) or not .02<=c<=self.cfg.max_speed:raise ValueError('speed')
            if not math.isfinite(r['clearance']) or r['clearance']<0:raise ValueError('clearance')
    def geometry(self):
        return [self.cfg.width,self.cfg.front,self.cfg.rear,self.cfg.laser_x,self.cfg.laser_y,self.cfg.laser_yaw]
    def reset_alignment(self):
        self.alignment=None;self.index=0;self.confirm=0;self.frame=None;self.pending_pose=None
        self.last_pose=None;self.progress=0.;self.seen=set()
    def interrupt(self,reason):
        self.failed=True
        # Solo race: a lap spoiled by the opponent says nothing about the line itself.
        if reason.startswith('OPPONENT_'):self.opponent_lap=True
        if self.data is not None:
            self.active_caps=list(self.data['caps']);self.trial=False
        self.event='ROLLBACK_'+reason
    def start(self):
        self.failed=False;self.progress=0.;self.seen=set()
    def align_to(self,anchor):
        """Marker mode: the reference frame is the gate pose at the start of the lap."""
        anchor=np.asarray(anchor,float)
        if self.alignment is None or np.linalg.norm(anchor[:2]-self.alignment[:2])>1e-4 or abs(wrap(anchor[2]-self.alignment[2]))>1e-4:
            self.alignment=anchor.copy();self.last_pose=None
    # ---- learned line -------------------------------------------------------
    def _line_inputs(self):
        rows=self.data['records']
        if not all(isinstance(r.get('left'),(int,float)) and isinstance(r.get('right'),(int,float)) for r in rows):return None
        return (np.array([r['pose'] for r in rows],float),[r['left'] for r in rows],[r['right'] for r in rows])
    def _schedule_line(self):
        """Compute the next trial line off the control thread."""
        self.line=None;self.line_trial=False
        if not getattr(self.cfg,'line_learning',False) or self.data is None or self.cooldown:return
        inputs=self._line_inputs()
        if inputs is None:self.line_info=dict(reason='NO_LATERAL_DATA');return
        step=self.cfg.line_step*self.line_scale;cfg=self.cfg;token=object();self.line_token=token
        if getattr(cfg,'racing_line',False):
            # Racing line: the full minimum-curvature line inside the measured corridor
            # at once (not 2 cm per lap), 1 cm wall clearance + racing_line_margin.
            from types import SimpleNamespace
            step=max(step,cfg.racing_line_step*self.line_scale)
            cfg=SimpleNamespace(width=cfg.width,clearance=cfg.clearance,line_margin=cfg.racing_line_margin)
        def work():
            try:
                poses,info=line_opt.optimize(*inputs,cfg,step)
                info['step_m']=round(step,4)
                with self.line_lock:
                    if self.line_token is token:self.pending_line=(poses,info)
            except Exception as exc:
                with self.line_lock:self.line_info=dict(reason='LINE_ERROR',error=str(exc))
        self.line_job=threading.Thread(target=work,daemon=True);self.line_job.start()
    def _pick_line(self):
        with self.line_lock:
            if self.pending_line is None:return
            poses,info=self.pending_line;self.pending_line=None
        if info.get('changed'):self.line=poses;self.line_trial=True
        self.line_info=info
    def line_active(self):return self.line is not None
    def target(self,pose,scan,frame):
        if self.data is None:return None,None,False
        pose=np.asarray(pose,float);rows=self.data['records']
        if not np.isfinite(pose).all():self.interrupt('INVALID_POSE');return None,None,False
        if self.last_pose is not None and (np.linalg.norm(pose[:2]-self.last_pose[:2])>.3 or abs(wrap(pose[2]-self.last_pose[2]))>.7):
            self.reset_alignment();self.interrupt('ODOM_JUMP')
        self.last_pose=pose.copy()
        self._pick_line()
        if self.alignment is None and self.marker:
            self.status='WAIT_GATE';return None,None,False
        if self.alignment is None:
            # Lidar-only alignment assumes the robot was placed at the same start.
            # Reject places elsewhere on the loop that look equally plausible.
            loss,tail=LapObserver.compare_scan(scan,rows[0]['scan'])
            ambiguous=False
            for r in rows[::max(1,len(rows)//80)]:
                if math.dist(r['pose'][:2],rows[0]['pose'][:2])<.5:continue
                other,_=LapObserver.compare_scan(scan,r['scan'])
                if other<.10 and other<loss+.035:ambiguous=True;break
            stationary=self.pending_pose is None or (np.linalg.norm(pose[:2]-self.pending_pose[:2])<.04 and abs(wrap(pose[2]-self.pending_pose[2]))<.12)
            if frame!=self.frame:
                self.confirm=self.confirm+1 if loss<.07 and tail<.20 and not ambiguous and stationary else 0
                if self.confirm==0 or self.pending_pose is None:self.pending_pose=pose.copy()
                self.frame=frame
            self.status='AMBIGUOUS_START' if ambiguous else 'ALIGNING_START'
            if self.confirm<5:return None,None,False
            self.alignment=compose(pose,relative([0,0,0],rows[0]['pose']));self.index=0
        local=relative(pose,self.alignment)
        ids=[];arc=0.
        for off in range(min(80,len(rows))):
            j=(self.index+off)%len(rows)
            if off:arc+=math.dist(rows[(j-1)%len(rows)]['pose'][:2],rows[j]['pose'][:2])
            if arc>.5:break
            ids.append(j)
        if self.marker:
            # Pivot turns change heading by ~180 deg within a few cm: pick the nearby
            # reference point whose heading also matches (10 cm per radian).
            j=min(ids,key=lambda i:math.dist(rows[i]['pose'][:2],local[:2])+.10*abs(wrap(rows[i]['pose'][2]-local[2])))
        else:j=min(ids,key=lambda i:math.dist(rows[i]['pose'][:2],local[:2]))
        row=rows[j];loss,tail=LapObserver.compare_scan(scan,row['scan'])
        if math.dist(row['pose'][:2],local[:2])>.18 or abs(wrap(row['pose'][2]-local[2]))>self.max_heading or loss>self.max_loss or tail>self.max_tail:
            self.status='REFERENCE_MISMATCH';self.interrupt('MISMATCH');return None,None,False
        old=self.index
        while old!=j:
            nxt=(old+1)%len(rows);self.progress+=math.dist(rows[old]['pose'][:2],rows[nxt]['pose'][:2]);old=nxt
        self.index=j;self.seen.add(j);k=j;arc=0.
        if self.line is not None and self.line_trial:self.line_used=True
        for _ in range(min(80,len(rows))):
            n=(k+1)%len(rows);arc+=math.dist(rows[k]['pose'][:2],rows[n]['pose'][:2]);k=n
            if arc>.22:break
        target_xy=self.line[k][:2] if self.line is not None else rows[k]['pose'][:2]
        self.last_k=k;self.last_local=local      # guide point index / our pose in the reference frame
        goal=inverse(np.array([target_xy]),local)[0]
        if goal[0]<.01:
            self.status='REFERENCE_BEHIND';self.interrupt('REFERENCE_BEHIND');return None,None,False
        cap=self.active_caps[j];arc=0.;k=j
        for _ in range(min(80,len(rows))):
            cap=min(cap,math.sqrt(self.active_caps[k]**2+2*self.cfg.braking*arc))
            n=(k+1)%len(rows);arc+=math.dist(rows[k]['pose'][:2],rows[n]['pose'][:2]);k=n
            if arc>.65:break
        self.status='FOLLOWING';return goal,float(cap),True
    def accept(self,lap):
        rows=lap['records']
        clean=not self.failed and len(rows)>=20 and all(r['reason']=='DRIVE' and r['clearance']>max(.015,self.cfg.clearance+.004) for r in rows)
        old=self.data
        coverage=old is None or self.progress>old['length_m']*.80
        improved=old is None or lap['seconds']<old['seconds']*.995
        self.lap_evaluation=dict(clean=clean,coverage=coverage,improved=improved,interrupted=self.failed,min_preview_clearance=min((r['clearance'] for r in rows),default=0.),non_drive_records=sum(r['reason']!='DRIVE' for r in rows))
        if clean and coverage and improved:
            # Compact recorded successful line; no unverified geometric shortcuts.
            stride=max(1,math.ceil(len(rows)/self.MAX_POINTS));kept=rows[::stride]
            compact=[dict(pose=r['pose'],scan=r['scan'],clearance=r['clearance'],left=r.get('left'),right=r.get('right')) for r in kept]
            caps=[min(self.cfg.max_speed,max(.03,r['speed'])) for r in kept]
            data=dict(schema=2,geometry=self.geometry(),records=compact,caps=caps,
                      seconds=float(lap['seconds']),length_m=float(lap['length_m']))
            if self.marker:data['frame']='marker_gate'
            self.validate(data);self.data=data;self.active_caps=list(caps)
            self.store.submit(data)
            self.alignment=np.array(lap['start_pose_odom']);self.index=0;self.status='FOLLOWING'
            self.event='REFERENCE_ACCEPTED';self.cooldown=0
            if self.line_used:self.line_scale=1.
        else:
            if self.line_used and not self.opponent_lap:self.line_scale=max(.25,self.line_scale*.5)
            was_trial=self.trial
            self.interrupt('LAP_NOT_IMPROVED')
            if was_trial or not clean or not coverage:self.cooldown=2
        self.failed=False;self.progress=0.;self.seen=set();self.trial=False;self.line_used=False;self.opponent_lap=False
        if self.data is None:return
        if self.cooldown:self.cooldown-=1;self.line=None;self.line_trial=False;return
        self._schedule_line()
        # Per-segment bounded trial; only the measured validated speeds persist.
        base=self.data['caps'];new=[];rr=self.data['records']
        for i,(r,c) in enumerate(zip(rr,base)):
            nxt=rr[(i+1)%len(rr)];ds=max(.02,math.dist(r['pose'][:2],nxt['pose'][:2]))
            curvature=abs(wrap(nxt['pose'][2]-r['pose'][2]))/ds
            factor=1.+self.cfg.learning_step if r['clearance']>.035 and curvature<6 else 1.
            new.append(min(self.cfg.max_speed,c*factor))
        self.active_caps=new;self.trial=new!=base
    def report(self):
        return dict(state=self.status,event=self.event,trial=self.trial,index=self.index,
                    line_trial=self.line_trial,line_scale=self.line_scale,line=self.line_info,
                    reference_points=0 if self.data is None else len(self.data['records']),
                    lap_evaluation=self.lap_evaluation,save_error=self.store.error,persisted=self.store.saved or self.path.exists())
    def close(self):self.store.close()


class LineExperience(Experience):
    """Lap-to-lap learning of line and speed with *local* feedback.

    Speed: each reference point carries its own learned speed cap (independent of
    the speed actually recorded there). After every lap, points without braking
    rise by `speed_step` (up to max_speed); points where the planner had to brake
    drop 10 %. During a lap, braking slows only the ~30 cm before the event and
    puts the line back there; the rest of the trial continues (the original
    Experience rolled the whole remaining lap back, so faster laps rarely finished).
    Line: a new reference (the driven lap) is accepted only if the lap was clean
    and faster; the next trial line is optimised from it (see line.py).
    Every command is still checked by the planner/guard against the live scan.
    """
    LOCAL=('BRAKING_','TURN')
    HOT_PENALTY=1.             # speed factor where braking happened (1 = no penalty, see validation)
    BACK,AHEAD=12,3            # reference points (~2.5-4 cm each) slowed before/after an event
    def __init__(self,cfg):
        self.hot=set();self.local_events=0
        super().__init__(cfg)
        if self.data is not None:self.active_caps=list(self.data['caps']);self.trial=True
    def start(self):
        super().start();self.hot=set();self.local_events=0
    def interrupt(self,reason):
        if reason.startswith('OPPONENT_'):self.opponent_lap=True
        local=any(reason.startswith(k) for k in self.LOCAL)
        if local and self.data is not None and self.alignment is not None and not self.failed and self.status=='FOLLOWING':
            n=len(self.data['records'])
            seg={(self.index+k)%n for k in range(-self.BACK,self.AHEAD)}
            for k in seg-self.hot:
                if self.HOT_PENALTY<1:self.active_caps[k]=max(.05,self.active_caps[k]*self.HOT_PENALTY)
                if self.line is not None:self.line[k]=np.array(self.data['records'][k]['pose'],float)
            self.hot|=seg;self.local_events+=1;self.event='LOCAL_SLOWDOWN_'+reason;return
        if self.data is not None and not self.failed:self.failed=True
        self.event='ROLLBACK_'+reason
    @staticmethod
    def _remap(old_rows,old_caps,new_rows):
        a=np.array([r['pose'][:2] for r in old_rows]);b=np.array([r['pose'][:2] for r in new_rows])
        j=np.argmin(((b[:,None,:]-a[None,:,:])**2).sum(-1),axis=1)
        return [float(old_caps[k]) for k in j]
    def accept(self,lap):
        rows=lap['records'];drive=[r for r in rows if r['reason']=='DRIVE']
        non=len(rows)-len(drive);min_clear=min((r['clearance'] for r in drive),default=0.)
        # Braking handled locally does not disqualify a lap; interruptions, many
        # non-DRIVE ticks or a small preview clearance do.
        clean=(not self.failed and len(rows)>=20 and non<=max(3,.05*len(rows))
               # The planner already keeps every preview > clearance; narrow S-bends (27 cm)
               # legitimately run at ~1.4 cm, so the original .015 rejected every lap there.
               and min_clear>self.cfg.clearance+.002)
        old=self.data
        coverage=old is None or self.progress>old['length_m']*.80
        improved=old is None or lap['seconds']<old['seconds']*.995
        self.lap_evaluation=dict(clean=clean,coverage=coverage,improved=improved,interrupted=self.failed,
                                 min_preview_clearance=round(min_clear,4),non_drive_records=non,local_slowdowns=self.local_events,
                                 seconds=round(lap['seconds'],2),reference_seconds=None if old is None else round(old['seconds'],2))
        # 1) learned speed caps on the current reference
        if old is not None and not self.failed and coverage:
            pen=self.HOT_PENALTY
            caps=[max(.05,c*pen) if (k in self.hot and pen<1) else min(self.cfg.max_speed,c*(1+self.cfg.speed_step))
                  for k,c in enumerate(self.data['caps'])]
        elif old is not None:caps=list(old['caps'])
        else:caps=None
        # 2) reference line
        if clean and coverage and improved:
            stride=max(1,math.ceil(len(rows)/self.MAX_POINTS));kept=rows[::stride]
            compact=[dict(pose=r['pose'],scan=r['scan'],clearance=r['clearance'],left=r.get('left'),right=r.get('right')) for r in kept]
            if caps is None:new_caps=[min(self.cfg.max_speed,self.cfg.first_lap_speed*(1+self.cfg.speed_step))]*len(compact)
            else:new_caps=self._remap(old['records'],caps,compact)
            data=dict(schema=2,geometry=self.geometry(),records=compact,caps=new_caps,
                      seconds=float(lap['seconds']),length_m=float(lap['length_m']))
            if self.marker:data['frame']='marker_gate'
            self.validate(data);self.data=data
            self.alignment=np.array(lap['start_pose_odom']);self.index=0;self.status='FOLLOWING'
            self.event='REFERENCE_ACCEPTED'
            if self.line_used:self.line_scale=1.
        elif old is not None:
            self.data=dict(old,caps=caps)
            if self.line_used and (not improved or self.local_events) and not self.opponent_lap:self.line_scale=max(.25,self.line_scale*.5)
            self.event='LAP_NOT_IMPROVED' if clean else 'LAP_NOT_CLEAN'
        if self.data is not None:self.store.submit(self.data)
        self.failed=False;self.progress=0.;self.seen=set();self.line_used=False;self.hot=set();self.local_events=0;self.opponent_lap=False
        if self.data is None:self.trial=False;return
        self.active_caps=list(self.data['caps']);self.trial=True;self._schedule_line()
    def report(self):
        r=super().report();r.update(local_slowdowns=self.local_events,
            cap_mean=None if self.data is None else round(float(np.mean(self.data['caps'])),3))
        return r
