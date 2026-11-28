import unittest, tempfile, math, json
from pathlib import Path
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.lap_observer import LapObserver,LapWriter

class Stage1(unittest.TestCase):
    def circle(self,m,sign=-1,visual=None,scan=None,start=0,frames=165):
        event=None;scan=[1.]*72 if scan is None else scan
        for i in range(frames):
            t=i*2*math.pi/160
            event=m.update([math.cos(t),sign*math.sin(t),sign*(t+math.pi/2)],scan,visual,start+i*.2,.12,.04,'DRIVE',visual is not None,start+i)
            if event and event.get('event')=='LAP_COMPLETE':return event
        return event
    def test_status_is_json_serializable(self):
        m=LapObserver(Config());self.circle(m,frames=50)
        json.dumps(m.status(),allow_nan=False)
    def test_camera_absent_lap(self):
        m=LapObserver(Config());e=self.circle(m)
        self.assertEqual(e['event'],'LAP_COMPLETE');self.assertEqual(m.laps,1)
        self.assertEqual(e['recognition'],'LIDAR_ODOM')
        self.assertFalse(m.status()['following_saved_path']);self.assertFalse(m.status()['speed_learning'])
    def test_camera_additional_evidence(self):
        m=LapObserver(Config());e=self.circle(m,visual=[1.,0.])
        self.assertEqual(e['recognition'],'LIDAR_ODOM_VISUAL')
    def test_ccw_rejected(self):
        m=LapObserver(Config());self.circle(m,sign=1);self.assertEqual(m.laps,0)
    def test_stationary_rejected(self):
        m=LapObserver(Config())
        for i in range(200):m.update([0,0,0],[1.]*72,None,i*.2,0,.04,'DRIVE',False,i)
        self.assertEqual(m.laps,0)
    def test_spin_rejected(self):
        m=LapObserver(Config())
        for i in range(165):m.update([0,0,-i*.04],[1.]*72,None,i*.2,0,.04,'TURN',False,i)
        self.assertEqual(m.laps,0)
    def test_wrong_scan_rejected(self):
        m=LapObserver(Config());m.update([1,0,-math.pi/2],[1.]*72,None,0,.1,.04,'DRIVE',False,-1)
        self.circle(m,scan=[2.]*72);self.assertEqual(m.laps,0)
    def test_incomplete_reset(self):
        m=LapObserver(Config());self.circle(m,frames=100);m.invalidate('STOP')
        self.circle(m,start=30,frames=80);self.assertEqual(m.laps,0)
    def test_duplicate_frame_not_counted(self):
        m=LapObserver(Config());self.circle(m,frames=155)
        # Finish close to the anchor, but repeat exactly one sensor frame.
        t=155*2*math.pi/160
        p=[math.cos(t),-math.sin(t),-t-math.pi/2]
        m.update(p,[1.]*72,None,32.,.1,.04,'DRIVE',False,999)
        for i in range(10):m.update(p,[1.]*72,None,32.1+i*.1,.1,.04,'DRIVE',False,999)
        self.assertEqual(m.laps,0)
    def test_odom_jump_resets(self):
        m=LapObserver(Config());m.update([0,0,0],[1.]*72,None,0,.1,.04,'DRIVE',False,0)
        e=m.update([2,0,0],[1.]*72,None,.1,.1,.04,'DRIVE',False,1)
        self.assertEqual(e['event'],'PARTIAL_LAP_RESET');self.assertEqual(m.laps,0)
    def test_bad_camera_is_extra_veto(self):
        m=LapObserver(Config());m.update([1,0,-math.pi/2],[1.]*72,[1.,0.],0,.1,.04,'DRIVE',True,-1)
        self.circle(m,visual=[0.,1.]);self.assertEqual(m.laps,0)
    def test_low_scan_coverage_no_lap(self):
        m=LapObserver(Config());self.circle(m,scan=[1.]*40+[0.]*32)
        self.assertEqual(m.laps,0)
    def test_turns_do_not_reset_partial_lap(self):
        m=LapObserver(Config())
        for i in range(165):
            t=i*2*math.pi/160
            m.update([math.cos(t),-math.sin(t),-t-math.pi/2],[1.]*72,None,i*.2,.12,.04,'TURN' if i%10==0 else 'DRIVE',False,i)
        self.assertEqual(m.laps,1)
    def test_write_failure_does_not_lose_count(self):
        with tempfile.TemporaryDirectory() as folder:
            blocked=Path(folder)/'not_a_directory';blocked.write_text('blocked')
            w=LapWriter(blocked);m=LapObserver(Config(),w);self.circle(m);w.close()
            self.assertEqual(m.laps,1);self.assertIsNotNone(w.error)
    def test_async_save(self):
        with tempfile.TemporaryDirectory() as folder:
            w=LapWriter(folder);m=LapObserver(Config(),w);self.circle(m);w.close()
            first=json.loads((Path(folder)/m.session/'first_lap.json').read_text())
            self.assertEqual(first['lap'],1);self.assertEqual(w.saved_laps,1)
            self.assertIsNone(w.error)
    def test_two_laps(self):
        m=LapObserver(Config())
        for i in range(325):
            t=i*2*math.pi/160
            m.update([math.cos(t),-math.sin(t),-t-math.pi/2],[1.]*72,None,i*.2,.12,.04,'DRIVE',False,i)
        self.assertEqual(m.laps,2);self.assertEqual(m.first['lap'],1);self.assertEqual(m.last['lap'],2)
    def test_too_short_loop_rejected(self):
        m=LapObserver(Config())
        for i in range(165):
            t=i*2*math.pi/160
            m.update([.25*math.cos(t),-.25*math.sin(t),-t-math.pi/2],[1.]*72,None,i*.2,.12,.04,'DRIVE',False,i)
        self.assertEqual(m.laps,0)

if __name__=='__main__':unittest.main()
