import unittest,tempfile,math,json
from pathlib import Path
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.experience import Experience

def lap(seconds=60):
    rows=[]
    for i in range(180):
        t=i*2*math.pi/180
        rows.append(dict(pose=[math.sin(t),math.cos(t)-1,-t],scan=[1.+i*.02]*72,clearance=.06,speed=.10,reason='DRIVE'))
    return dict(records=rows,seconds=seconds,length_m=6.28,start_pose_odom=[0,0,0])

class ExperienceTests(unittest.TestCase):
    def make(self,folder):return Experience(Config(memory_dir=folder))
    def test_reference_size_limit(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);a=lap();a['records']=a['records']*20
            e.accept(a);self.assertLessEqual(len(e.data['records']),1200);e.close()
    def test_save_reload_and_alignment(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.close()
            e=self.make(d)
            for i in range(5):g,c,ok=e.target([3,4,0],[1.]*72,i)
            self.assertTrue(ok);self.assertGreater(g[0],0);self.assertEqual(c,.1);e.close()
    def test_corrupt_fallback(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'integrated/reference.json';p.parent.mkdir();p.write_text('bad')
            e=self.make(d);self.assertIsNone(e.data);self.assertTrue(e.status.startswith('INVALID_REFERENCE'));e.close()
    def test_trial_not_persisted_and_rollback(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());self.assertTrue(e.trial)
            self.assertGreater(e.active_caps[0],e.data['caps'][0]);e.interrupt('OBSTACLE')
            self.assertEqual(e.active_caps,e.data['caps']);e.close()
    def test_bad_lap_does_not_replace(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.failed=True;e.accept(lap(40))
            self.assertEqual(e.data['seconds'],60);e.close()
    def test_ambiguous_start_no_alignment(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);a=lap()
            for r in a['records']:r['scan']=[1.]*72
            e.accept(a);e.reset_alignment()
            for i in range(8):_,_,ok=e.target([0,0,0],[1.]*72,i)
            self.assertFalse(ok);self.assertEqual(e.status,'AMBIGUOUS_START');e.close()
    def test_wrong_heading_fallback(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());_,_,ok=e.target([0,0,1.], [1.]*72,1)
            self.assertFalse(ok);e.close()
    def test_slower_rolls_back(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.progress=6.3;e.accept(lap(70))
            self.assertFalse(e.trial);self.assertEqual(e.data['seconds'],60);e.close()
    def test_faster_validated_replace(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.progress=6.3;e.accept(lap(55))
            self.assertEqual(e.data['seconds'],55);e.close()
    def test_stationary_same_frame_no_alignment(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.reset_alignment()
            for i in range(8):_,_,ok=e.target([0,0,0],[1.]*72,1)
            self.assertFalse(ok);e.close()
    def test_trial_resumes_after_failed_trial_cooldown(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d);e.accept(lap());e.progress=6.3;e.accept(lap(70))
            self.assertFalse(e.trial)
            for _ in range(2):e.progress=6.3;e.accept(lap(60))
            self.assertTrue(e.trial);e.close()
    def test_repeated_measured_improvements_persist(self):
        with tempfile.TemporaryDirectory() as d:
            e=self.make(d)
            for n in range(12):
                a=lap(60/(1.02**n))
                for row in a['records']:row['speed']=min(.25,.1*1.02**n)
                e.progress=6.3;e.accept(a)
            self.assertLess(e.data['seconds'],50);e.close()
            e=self.make(d);self.assertLess(e.data['seconds'],50);e.close()
if __name__=='__main__':unittest.main()
