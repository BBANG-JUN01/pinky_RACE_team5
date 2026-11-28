import unittest
from unittest.mock import patch
from pinky_loop_racer.config import Config
from pinky_loop_racer.planning import Planner
from test_core import observation
class Continuity(unittest.TestCase):
 def test_unmatched_speed_cap(self):
  p=Planner(Config()).plan(observation(),(0,0),.22)
  self.assertGreater(p.v,0);self.assertLessEqual(p.v,.22)
 def test_clock_does_not_select_direction(self):
  with patch('pinky_loop_racer.planning.time.monotonic',side_effect=[0,100]):a=Planner(Config()).plan(observation(),(0,0),.1)
  with patch('pinky_loop_racer.planning.time.monotonic',side_effect=[0,.001]):b=Planner(Config()).plan(observation(),(0,0),.1)
  self.assertEqual((a.v,a.w,a.candidates),(b.v,b.w,b.candidates))
