import unittest, math, tempfile
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.geometry import body_distance,transform,inverse,advance
from pinky_loop_racer.sensing import Scan,Observation,rollout
from pinky_loop_racer.planning import Planner,slew
from pinky_loop_racer.memory import LapMemory
from pinky_loop_racer.vision import CameraFeatures,similarity


def observation(r=None):
    return Observation(Scan(np.full(720,2.) if r is None else r,-math.pi,2*math.pi/720,.02,8.,0),Config())

class Core(unittest.TestCase):
    def test_stationary_unknown_rear_numerics(self):
        r=np.full(720,2.);r[350:370]=float('nan')
        self.assertTrue(observation(r).check(np.zeros((12,3)))[0])
    def test_local_odometry_jump(self):
        from pinky_loop_racer.odometry import LocalOdometry
        o=LocalOdometry();hits=np.array([[1.,0.],[0.,1.]])
        o.update(np.zeros(3),hits);p=o.update(np.array([.02,0,0]),hits)
        self.assertAlmostEqual(p[0],.02)
        o.update(np.array([4.,0,0]),hits);self.assertTrue(o.reset_detected)
        with self.assertRaises(ValueError):o.update(np.array([float('nan'),0,0]),hits)
    def test_config(self):
        for key,value in [('max_speed',.8),('laser_yaw',float('nan')),('clearance',0),('braking',-1)]:
            with self.assertRaises(ValueError):Config(**{key:value}).validate()
    def test_geometry(self):
        p=np.array([[.3,.2],[-.3,.5]]);pose=[.5,.6,.7]
        np.testing.assert_allclose(inverse(transform(p,pose),pose),p)
        self.assertLess(body_distance([[0,0]],[[0,0,0]],Config())[0],0)
        self.assertAlmostEqual(body_distance([[0,.075]],[[0,0,0]],Config())[0],.015)
    def test_open_moves(self):
        result=Planner(Config()).plan(observation(),(0,0),.12)
        self.assertEqual(result.reason,'DRIVE');self.assertGreater(result.v,0)
    def test_close_hit_not_removed(self):
        r=np.full(720,2.);r[0]=.04
        self.assertFalse(observation(r).check([[0,0,0]])[0])
    def test_unknown_forward_rejected(self):
        r=np.full(720,2.);r[:10]=float('nan');r[-10:]=float('nan')
        self.assertFalse(observation(r).check(rollout(.1,0,Config(),.1))[0])
    def test_bad_coverage(self):
        with self.assertRaises(ValueError):observation(np.full(720,float('nan')))
    def test_slew_limits(self):
        c=Config();prev=(0.,0.)
        for _ in range(100):
            cur=slew(prev,(.22,1.4),.025,c)
            self.assertLessEqual(cur[0]-prev[0],c.acceleration*.025+1e-9)
            self.assertLessEqual(abs(cur[0]*cur[1]),c.lateral_acceleration+1e-9)
            self.assertLessEqual(cur[0]+abs(cur[1])*c.wheel_separation/2,c.wheel_speed+1e-9)
            prev=cur
    def test_braking_distance(self):
        c=Config();p=rollout(.2,0,c,.2,.2)
        self.assertGreater(p[-1,0],.2*.2+.2**2/(2*c.braking)-.005)
        self.assertLess(np.max(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1)),.0081)
    def test_camera(self):
        f=CameraFeatures();blank=f.update(np.zeros((72,96,3),dtype=np.uint8),0)
        self.assertIsNone(blank['descriptor'])
        img=np.random.default_rng(3).integers(0,256,(72,96,3),dtype=np.uint8)
        a=f.update(img,1);b=f.update(img,1.2)
        self.assertGreater(similarity(a['descriptor'],b['descriptor']),.999)
        self.assertFalse(b['looming'])
    def test_verified_lap(self):
        with tempfile.TemporaryDirectory() as d:
            m=LapMemory(Config(memory_dir=d));visual=[1.,0.];scan=[1.]*36;event=None
            for i in range(165):
                t=i*2*math.pi/160
                event=m.update([math.cos(t),-math.sin(t),-t-math.pi/2],scan,visual,i*.2,.12,.04,'DRIVE',True)
                if event:break
            self.assertIsNotNone(event);self.assertTrue(event['best_updated']);self.assertEqual(m.laps,1)
            from pathlib import Path
            self.assertTrue((Path(d)/'last_lap.json').exists())
    def test_no_camera_no_false_lap(self):
        with tempfile.TemporaryDirectory() as d:
            m=LapMemory(Config(memory_dir=d))
            for i in range(165):
                t=i*2*math.pi/160
                m.update([math.cos(t),-math.sin(t),-t-math.pi/2],[1.]*36,None,i*.2,.1,.04,'DRIVE',False)
            self.assertEqual(m.laps,0)
    def test_counterclockwise_no_lap(self):
        with tempfile.TemporaryDirectory() as d:
            m=LapMemory(Config(memory_dir=d))
            for i in range(165):
                t=i*2*math.pi/160
                m.update([math.cos(t),math.sin(t),t+math.pi/2],[1.]*36,[1.,0.],i*.2,.1,.04,'DRIVE',True)
            self.assertEqual(m.laps,0)

if __name__=='__main__':unittest.main()
