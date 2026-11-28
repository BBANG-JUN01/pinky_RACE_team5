"""Stage 1: observe completed laps without changing steering or speed."""
import json, math, queue, threading, time, uuid
from pathlib import Path
import numpy as np
from .geometry import wrap, relative
from .memory import atomic_json
from .vision import similarity

class LapWriter:
    """Filesystem writes never execute in the control callback."""
    def __init__(self, folder):
        self.folder=Path(folder).expanduser();self.jobs=queue.Queue(maxsize=4)
        self.error=None;self.saved_laps=0;self.dropped=0
        self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def submit(self,lap):
        try:self.jobs.put_nowait(lap);return True
        except queue.Full:self.dropped+=1;self.error='SAVE_QUEUE_FULL';return False
    def work(self):
        while True:
            lap=self.jobs.get()
            try:
                if lap is None:return
                folder=self.folder/lap['session']
                atomic_json(folder/f"lap_{lap['lap']:03d}.json",lap)
                atomic_json(folder/'last_lap.json',lap)
                if lap['lap']==1:atomic_json(folder/'first_lap.json',lap)
                atomic_json(self.folder/'latest_session.json',dict(session=lap['session'],folder=str(folder),lap=lap['lap']))
                files=sorted(self.folder.glob('*/lap_*.json'),key=lambda p:p.stat().st_mtime)
                for old in files[:-20]:old.unlink()
                sessions=sorted([p for p in self.folder.iterdir() if p.is_dir() and (p/'last_lap.json').exists()],key=lambda p:p.stat().st_mtime)
                for old_session in sessions[:-3]:
                    for name in ('first_lap.json','last_lap.json'):
                        (old_session/name).unlink(missing_ok=True)
                    try:old_session.rmdir()
                    except OSError:pass
                self.saved_laps=lap['lap'];self.error=None
            except Exception as exc:self.error=str(exc)
            finally:self.jobs.task_done()
    def close(self):
        # Called after controller spin stops, not on the motion-critical path.
        try:self.jobs.put(None,timeout=2.)
        except queue.Full:return
        self.thread.join(timeout=3.)

class LapObserver:
    def __init__(self,cfg,writer=None):
        self.cfg=cfg;self.writer=writer;self.session=time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]
        self.laps=0;self.first=None;self.last=None;self.last_event=None
        self.clear('WAIT_START')
    def clear(self,reason='WAIT_START'):
        self.anchor=None;self.scan_anchor=None;self.visual_anchor=None
        self.gate_until=None;self.gate_valid=0
        self.previous=None;self.started=None;self.distance=0.;self.yaw_sum=0.
        self.departed=False;self.records=[];self.area2=0.;self.first_xy=None
        self.last_record=None;self.last_frame=None;self.confirmations=0;self.confirmed_since=None
        self.diagnostic=dict(reason=reason,stage=1,laps=self.laps)
    def invalidate(self,reason):
        # An interrupted run cannot be mistaken for a continuous complete lap.
        self.clear('PARTIAL_LAP_RESET_'+reason)
    @staticmethod
    def compare_scan(a,b):
        a,b=np.asarray(a,float),np.asarray(b,float)
        good=np.isfinite(a)&np.isfinite(b)&(a>0)&(b>0)
        if good.mean()<.80:return 1.,1.
        diff=np.abs(a[good]-b[good])/np.maximum(.2,b[good])
        return float(np.median(diff)),float(np.quantile(diff,.9))
    def begin(self,pose,scan,visual,now,keep_anchor=False):
        if not keep_anchor:
            self.anchor=pose.copy();self.scan_anchor=list(scan);self.visual_anchor=visual
        self.previous=pose.copy();self.started=now;self.distance=0.;self.yaw_sum=0.
        self.departed=False;self.records=[];self.area2=0.;self.first_xy=pose[:2].copy()
        self.last_record=None;self.confirmations=0;self.confirmed_since=None
        self.gate_until=None;self.gate_valid=0
    def update(self,pose,scan,visual,now,speed,clearance,reason,camera_ok,frame_id):
        if frame_id==self.last_frame:return None
        self.last_frame=frame_id
        pose=np.asarray(pose,float)
        scan=np.asarray(scan,float)
        if pose.shape!=(3,) or not np.all(np.isfinite(pose)) or scan.shape!=(72,):
            self.invalidate('INVALID_INPUT');return None
        if self.previous is None:self.begin(pose,scan,visual,now)
        if len(self.records)>=3000 or now-self.started>600:
            self.clear('PARTIAL_LAP_LIMIT');return {'event':'PARTIAL_LAP_RESET','reason':'PARTIAL_LAP_LIMIT'}
        step=float(np.linalg.norm(pose[:2]-self.previous[:2]));turn=wrap(pose[2]-self.previous[2])
        if step>.25 or abs(turn)>.6 or now<self.started:
            self.clear('ODOM_OR_TIME_JUMP');return {'event':'PARTIAL_LAP_RESET','reason':'ODOM_OR_TIME_JUMP'}
        previous_relative=relative(self.previous,self.anchor)
        current_relative=relative(pose,self.anchor)
        crossed=previous_relative[0]<0<=current_relative[0] and abs(current_relative[1])<.20
        self.area2+=float(self.previous[0]*pose[1]-pose[0]*self.previous[1])
        self.distance+=step;self.yaw_sum+=turn;self.previous=pose.copy()
        start_distance=float(np.linalg.norm(pose[:2]-self.anchor[:2]))
        self.departed |= start_distance>.55
        if self.last_record is None or np.linalg.norm(pose[:2]-self.last_record[:2])>.025 or now-self.started-self.records[-1]['t']>.5:
            row=dict(pose=relative(pose,self.anchor).tolist(),t=float(now-self.started),
                     speed=float(speed),clearance=float(min(5.,clearance)),reason=reason,
                     scan=scan.tolist(),visual=visual,camera_ok=bool(camera_ok))
            self.records.append(row);self.last_record=pose.copy()
        heading=abs(wrap(pose[2]-self.anchor[2]));loss,tail=self.compare_scan(scan,self.scan_anchor)
        visual_score=similarity(visual,self.visual_anchor)
        visual_ok=visual_score is None or visual_score>.72
        area=float(.5*(self.area2+pose[0]*self.first_xy[1]-self.first_xy[0]*pose[1]))
        checks=dict(departed=self.departed,enough_distance=self.distance>self.cfg.min_lap_distance,
                    enough_time=now-self.started>self.cfg.min_lap_seconds,near_start=start_distance<.20,
                    heading_match=heading<.35,clockwise_turn=-7.5<self.yaw_sum<-5.0,
                    clockwise_area=area<-.10,scan_match=loss<.10 and tail<.28,visual_consistent=visual_ok)
        # A fixed start plane makes lap timing independent of the proximity window.
        # Arm only after a complete clockwise tour. Scan/visual evidence still veto.
        gate_checks=dict(checks)
        gate_checks['scan_match']=loss<.25 and tail<.65
        checks['scan_match']=gate_checks['scan_match']
        if crossed and all(v for k,v in gate_checks.items() if k!='scan_match'):
            self.gate_until=now+.6
        if self.gate_until is not None and now<=self.gate_until and all(gate_checks.values()):
            self.gate_valid+=1
        else:self.gate_valid=0
        closure=self.gate_valid>=1
        # Missed evidence never counts multiple tours as one lap. Reset timing and
        # rotation after passing the start region, preserving the fixed start frame.
        if self.yaw_sum<-7.5 and self.departed:
            self.begin(pose,scan,visual,now,keep_anchor=True)
            return {'event':'PARTIAL_LAP_RESET','reason':'MISSED_FINISH_RETRY','evidence':checks,'scan_loss':loss,'scan_tail':tail,'pose':pose.tolist()}
        if closure:
            if self.confirmed_since is None:self.confirmed_since=now
            self.confirmations+=1
        else:self.confirmations=0;self.confirmed_since=None
        self.diagnostic=dict(stage=1,reason='CONFIRMING_FINISH' if closure else 'RECORDING',laps=self.laps,
                             travelled_m=round(self.distance,3),elapsed_s=round(now-self.started,1),
                             start_distance_m=round(start_distance,3),heading_error_rad=round(heading,3),
                             clockwise_yaw_rad=round(self.yaw_sum,3),area_m2=round(area,3),
                             scan_loss=round(loss,3),scan_tail_loss=round(tail,3),visual_similarity=visual_score,
                             confirmations=self.confirmations,checks=checks,following_saved_path=False,speed_learning=False)
        if self.confirmations<3 or now-self.confirmed_since<.15:return None
        self.laps+=1
        lap=dict(schema=2,stage=1,session=self.session,lap=self.laps,seconds=float(now-self.started),
                 length_m=self.distance,clockwise_area_m2=area,net_yaw_rad=self.yaw_sum,
                 recognition='LIDAR_ODOM'+('_VISUAL' if visual_score is not None else ''),
                 closure_scan_loss=loss,closure_scan_tail_loss=tail,records=self.records,
                 coordinate_frame='wheel_odom_relative_to_start',start_pose_odom=self.anchor.tolist(),
                 following_saved_path=False,speed_learning=False)
        if self.first is None:self.first=lap
        self.last=lap
        queued=self.writer.submit(lap) if self.writer is not None else False
        event=dict(event='LAP_COMPLETE',stage=1,session=self.session,lap=self.laps,
                   seconds=lap['seconds'],length_m=lap['length_m'],recognition=lap['recognition'],save_queued=queued)
        self.last_event=event
        self.begin(pose,scan,visual,now,keep_anchor=True)
        # Keep the geometric finish plane fixed; use the latest verified crossing
        # appearance instead of the hand-placed initial lateral position.
        self.scan_anchor=scan.tolist();self.visual_anchor=visual
        self.diagnostic.update(laps=self.laps,reason='LAP_COMPLETE',last_lap_seconds=lap['seconds'])
        return event
    def status(self):
        result=dict(self.diagnostic)
        if self.writer is not None:result.update(saved_laps=self.writer.saved_laps,save_error=self.writer.error)
        return result


class MarkerLapObserver(LapObserver):
    """Laps are timed between crossings of the ArUco marker gate.

    The first crossing after arming starts lap timing (the stretch from the
    start position to the gate is an out-lap). Each later crossing completes a
    lap if the robot left the gate, drove far/long enough and turned one full
    revolution (either direction). Records are stored relative to the gate pose
    at the start of the lap, so saved laps share one track frame.
    """
    GATE_SLACK=.05
    def clear(self,reason='WAIT_GATE'):
        super().clear(reason)
        self.waiting_previous=getattr(self,'waiting_previous',None)
    def invalidate(self,reason):
        self.clear('PARTIAL_LAP_RESET_'+reason)
    def _crossed(self,before,after,gate):
        if gate is None or before is None:return False
        # Compare against where we were relative to the gate AS IT WAS last cycle: the line is
        # re-localised (lidar) on the approach and can jump ~0.2 m back past the robot; with the
        # new gate both poses were already "past" and the crossing was missed (field test 11-27).
        last=getattr(self,'_last_rel',None)
        b=last if last is not None and np.linalg.norm(np.asarray(before)[:2]-getattr(self,'_last_pose',before)[:2])<1e-9 else relative(before,gate)
        a=relative(after,gate);self._last_rel=a;self._last_pose=np.asarray(after,float).copy()
        half=self.gate_half_width+self.GATE_SLACK
        return b[0]<0<=a[0] and abs(a[1])<half and abs(wrap(after[2]-gate[2]))<1.0
    def update(self,pose,scan,visual,now,speed,clearance,reason,camera_ok,frame_id,gate=None,gate_half_width=None,lateral=None):
        if frame_id==self.last_frame:return None
        self.last_frame=frame_id
        pose=np.asarray(pose,float);scan=np.asarray(scan,float)
        if pose.shape!=(3,) or not np.all(np.isfinite(pose)) or scan.shape!=(72,):
            self.invalidate('INVALID_INPUT');return None
        gate=None if gate is None else np.asarray(gate,float)
        if gate_half_width:self.gate_half_width=float(gate_half_width)
        elif not hasattr(self,'gate_half_width'):self.gate_half_width=.25
        if self.started is None:
            before=self.waiting_previous;self.waiting_previous=pose.copy()
            if before is not None and (np.linalg.norm(pose[:2]-before[:2])>.25 or now<getattr(self,'waiting_time',now)):before=None
            self.waiting_time=now
            if self._crossed(before,pose,gate):
                self._start_lap(pose,scan,visual,now,gate)
                return {'event':'LAP_START','gate':gate.tolist()}
            self.diagnostic=dict(stage=1,reason='WAIT_GATE' if gate is not None else 'WAIT_GATE_MARKERS',laps=self.laps,
                                 gate_known=gate is not None)
            return None
        if len(self.records)>=3000 or now-self.started>600:
            self.clear('PARTIAL_LAP_LIMIT');return {'event':'PARTIAL_LAP_RESET','reason':'PARTIAL_LAP_LIMIT'}
        step=float(np.linalg.norm(pose[:2]-self.previous[:2]));turn=wrap(pose[2]-self.previous[2])
        if step>.25 or abs(turn)>.6 or now<self.started:
            self.clear('ODOM_OR_TIME_JUMP');return {'event':'PARTIAL_LAP_RESET','reason':'ODOM_OR_TIME_JUMP'}
        before=self.previous
        self.area2+=float(self.previous[0]*pose[1]-pose[0]*self.previous[1])
        self.distance+=step;self.yaw_sum+=turn;self.previous=pose.copy()
        ref=gate if gate is not None else self.anchor
        start_distance=float(np.linalg.norm(pose[:2]-ref[:2]))
        self.departed|=start_distance>.55
        if self.last_record is None or np.linalg.norm(pose[:2]-self.last_record[:2])>.025 or now-self.started-self.records[-1]['t']>.5:
            left,right=lateral if lateral is not None else (None,None)
            row=dict(pose=relative(pose,self.anchor).tolist(),t=float(now-self.started),
                     speed=float(speed),clearance=float(min(5.,clearance)),reason=reason,
                     scan=scan.tolist(),visual=visual,camera_ok=bool(camera_ok),left=left,right=right)
            self.records.append(row);self.last_record=pose.copy()
        checks=dict(departed=self.departed,enough_distance=self.distance>self.cfg.min_lap_distance,
                    enough_time=now-self.started>self.cfg.min_lap_seconds,full_turn=5.0<abs(self.yaw_sum)<7.5)
        crossed=self._crossed(before,pose,gate)
        self.diagnostic=dict(stage=1,reason='RECORDING',laps=self.laps,travelled_m=round(self.distance,3),
                             elapsed_s=round(now-self.started,1),gate_distance_m=round(start_distance,3),
                             turned_rad=round(self.yaw_sum,3),checks=checks,gate_known=gate is not None,
                             following_saved_path=False,speed_learning=False)
        if self.departed and abs(self.yaw_sum)>7.5:
            # Passed the gate without seeing a valid crossing: never merge two tours.
            self.clear('MISSED_GATE_RETRY');self.waiting_previous=pose.copy()
            return {'event':'PARTIAL_LAP_RESET','reason':'MISSED_GATE_RETRY','evidence':checks,'pose':pose.tolist()}
        if not crossed:return None
        if not all(checks.values()):
            if self.departed:
                # Crossed early/short (e.g. a shortcut or reversal): restart timing here.
                self._start_lap(pose,scan,visual,now,gate)
                return {'event':'PARTIAL_LAP_RESET','reason':'GATE_CROSSED_INCOMPLETE','evidence':checks}
            return None
        self.laps+=1
        area=float(.5*(self.area2+pose[0]*self.first_xy[1]-self.first_xy[0]*pose[1]))
        lap=dict(schema=2,stage=1,session=self.session,lap=self.laps,seconds=float(now-self.started),
                 length_m=self.distance,clockwise_area_m2=area,net_yaw_rad=self.yaw_sum,
                 recognition='ARUCO_GATE',records=self.records,coordinate_frame='marker_gate',
                 start_pose_odom=self.anchor.tolist(),following_saved_path=False,speed_learning=False)
        if self.first is None:self.first=lap
        self.last=lap
        queued=self.writer.submit(lap) if self.writer is not None else False
        event=dict(event='LAP_COMPLETE',stage=1,session=self.session,lap=self.laps,
                   seconds=lap['seconds'],length_m=lap['length_m'],recognition=lap['recognition'],save_queued=queued)
        self.last_event=event
        self._start_lap(pose,scan,visual,now,gate)
        self.diagnostic.update(laps=self.laps,reason='LAP_COMPLETE',last_lap_seconds=lap['seconds'])
        return event
    def _start_lap(self,pose,scan,visual,now,gate):
        self.begin(gate.copy(),scan,visual,now)
        self.previous=pose.copy();self.first_xy=pose[:2].copy()
    def reanchor(self,gate):
        """Replace the anchor of a lap that just started (lidar-corrected gate heading)."""
        if self.started is not None and not self.records:self.anchor=np.asarray(gate,float).copy();return True
        return False
