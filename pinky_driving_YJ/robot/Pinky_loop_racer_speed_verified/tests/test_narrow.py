import unittest,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'validation'))
from gap_test import FineWorld
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation,rollout
from pinky_loop_racer.planning import Planner
class NarrowTests(unittest.TestCase):
 def test_body_width(self):self.assertEqual(Config().width,.12)
 def test_aligned_15cm(self):
  c=Config();w=FineWorld([(-.4,-.075,1.6,.075)]);o=Observation(w.scan([0,0,0],c),c,age=.1)
  p=Planner(c).plan(o,(0,0),.22)
  self.assertEqual(p.reason,'DRIVE');self.assertGreater(p.v,0);self.assertLessEqual(p.v,.04)
 def test_14cm_not_forced(self):
  c=Config();w=FineWorld([(-.4,-.07,1.6,.07)]);o=Observation(w.scan([0,0,0],c),c,age=.1)
  self.assertEqual(Planner(c).plan(o,(0,0),.22).v,0)
 def test_rotated_body_not_exempt(self):
  c=Config();w=FineWorld([(-.4,-.075,1.6,.075)]);o=Observation(w.scan([0,0,.1],c),c,age=.1)
  self.assertFalse(o.check(rollout(.04,0,c,.2))[0])
 def test_occlusion_edge_not_interpolated(self):
  c=Config();w=FineWorld([(-.4,-.075,1.6,.075)]);scan=w.scan([0,0,0],c)
  scan.ranges[0]=.06;o=Observation(scan,c)
  self.assertFalse(o.check(rollout(.04,0,c,.2))[0])
