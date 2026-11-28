import unittest,math,json
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.planning import Plan
from pinky_loop_racer.recovery import PivotRecovery
from pinky_loop_racer.sensing import Observation,Scan

class Open:
    age=0.;cfg=Config();pad=.012
    def visible(self,points):return np.ones(len(points),dtype=bool)
    def check(self,path):return True,'CLEAR',.08
class Blocked(Open):
    def check(self,path):return False,'OBSTACLE',.002

class RecoveryTests(unittest.TestCase):
    def boot(self,r,obs=None,pose=None):
        obs=Open() if obs is None else obs;pose=[0.,0.,0.] if pose is None else pose
        r.apply(Plan(reason='NO_OBSERVED_SAFE_PATH'),obs,(0,0),pose,0.)
        return r.apply(Plan(reason='NO_OBSERVED_SAFE_PATH'),obs,(0,0),pose,.4)
    def test_normal_unchanged(self):
        r=PivotRecovery(Config());p=Plan(.1,.2,'DRIVE')
        self.assertIs(r.apply(p,Open(),(0,0),[0,0,0],0),p)
    def test_verify_block_before_pivot(self):
        r=PivotRecovery(Config());p=r.apply(Plan(reason='TURN'),Open(),(0,0),[0,0,0],0)
        self.assertEqual(p.reason,'RECOVERY_WAIT_STILL');self.assertEqual(p.w,0)
    def test_pivot_requires_clear_sweep(self):
        r=PivotRecovery(Config());p=self.boot(r,Blocked())
        self.assertEqual((p.v,p.w),(0.,0.));self.assertNotEqual(p.reason,'RECOVERY_PIVOT')
    def test_observed_exit_pivots(self):
        r=PivotRecovery(Config());p=self.boot(r)
        self.assertEqual(p.reason,'RECOVERY_PIVOT');self.assertEqual(p.v,0)
        self.assertLessEqual(abs(p.w),.35)
    def test_recent_route_reverse(self):
        r=PivotRecovery(Config())
        for x in np.linspace(0,.5,30):r.observe([x,0,0])
        path=np.array([[0,0,0],[-.08,0,math.pi]])
        self.assertTrue(r.reverses(path,[.5,0,0]))
        self.assertFalse(r.reverses(np.array([[0,0,0],[.08,0,0]]),[.5,0,0]))
    def test_parallel_lane_not_forbidden(self):
        r=PivotRecovery(Config())
        for x in np.linspace(0,.5,30):r.observe([x,0,0])
        self.assertFalse(r.reverses(np.array([[0,0,0],[-.08,0,math.pi]]),[.5,.25,0]))
    def test_no_infinite_spin(self):
        r=PivotRecovery(Config());self.boot(r)
        p=r.apply(Plan(reason='TURN'),Open(),(0,0),[0,0,-1.7],.5)
        self.assertEqual(p.reason,'RECOVERY_LIMIT_REACHED');self.assertEqual(p.w,0)
    def test_timeout_holds(self):
        r=PivotRecovery(Config());self.boot(r)
        p=r.apply(Plan(reason='TURN'),Open(),(0,0),[0,0,0],11.)
        self.assertEqual(p.reason,'RECOVERY_LIMIT_REACHED')
    def test_forward_resume(self):
        r=PivotRecovery(Config());self.boot(r);p=Plan(.1,0,'DRIVE')
        self.assertIs(r.apply(p,Open(),(0,0),[0,0,0],.5),p)
    def test_odom_jump_disables_reference(self):
        r=PivotRecovery(Config());r.observe([0,0,0]);r.observe([2,0,0])
        self.assertFalse(r.reference_allowed)
    def test_saved_lap_only_when_matching(self):
        r=PivotRecovery(Config());lap=dict(start_pose_odom=[0,0,0],records=[dict(pose=[i*.03,0,0],scan=[1.]*72) for i in range(20)])
        goal=r.reference_goal(lap,[.12,0,0],[1.]*72)
        self.assertIsNotNone(goal);self.assertGreater(goal[0],0)
        self.assertIsNone(r.reference_goal(lap,[.12,0,math.pi],[1.]*72))
        self.assertIsNone(r.reference_goal(lap,[4,4,0],[1.]*72))
    def test_real_scan_close_obstacle_stays_still(self):
        c=Config();ranges=np.full(720,2.);ranges[0]=.04
        obs=Observation(Scan(ranges,-math.pi,2*math.pi/720,.02,8.,0.),c)
        p=self.boot(PivotRecovery(c),obs)
        self.assertEqual((p.v,p.w),(0.,0.))
    def test_status_serializable(self):
        r=PivotRecovery(Config());self.boot(r);json.dumps(r.info,allow_nan=False)

if __name__=='__main__':unittest.main()
