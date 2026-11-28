import unittest
from pinky_loop_racer.config import Config
from pinky_loop_racer.planning import Planner
from pinky_loop_racer.sensing import Observation
from validation.simulate import World,scenarios
class SpeedPreview(unittest.TestCase):
 def test_straight_allows_025(self):
  c=Config();w=World(scenarios(.3)['straight'][0]);p=Planner(c).plan(Observation(w.scan([0,0,0],c),c),(0,0),.25)
  self.assertAlmostEqual(p.v,.25)
 def test_bend_preview_caps_before_turn(self):
  c=Config();w=World(scenarios(.3)['left90'][0]);o=Observation(w.scan([.75,0,0],c),c)
  p=Planner(c).plan(o,(.1,0),.25)
  self.assertLessEqual(p.v,.14)
 def test_cap_never_exceeded(self):
  c=Config();w=World(scenarios(.3)['straight'][0]);o=Observation(w.scan([0,0,0],c),c)
  self.assertLessEqual(Planner(c).plan(o,(0,0),.12).v,.12)
 def test_drs_zone_raises_bend_cap(self):
  """User 11-27: inside the DRS zone keep it faster into/through the corner (0.20, not 0.14)."""
  c=Config();w=World(scenarios(.3)['left90'][0]);o=Observation(w.scan([.75,0,0],c),c)
  pl=Planner(c);pl.corner_cap=c.drs_corner_speed
  p=pl.plan(o,(.1,0),.25)
  self.assertGreater(p.v,.14);self.assertLessEqual(p.v,c.drs_corner_speed+1e-9)
