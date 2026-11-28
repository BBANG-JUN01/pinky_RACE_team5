import unittest,numpy as np
from pinky_loop_racer.local_route import local_guide
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation
from validation.simulate import World,scenarios
class LocalRoute(unittest.TestCase):
 def test_left_right_goal(self):
  c=Config()
  for name,sign in [('left90',1),('right90',-1)]:
   w=World(scenarios(.25)[name][0]);o=Observation(w.scan([.9,0,0],c),c)
   g=local_guide(o);self.assertIsNotNone(g);self.assertGreater(sign*g[1],0)
 def test_no_exit_does_not_invent_space(self):
  c=Config();w=World([(-.12,-.10,.12,.10)]);o=Observation(w.scan([0,0,0],c),c)
  self.assertIsNone(local_guide(o))
