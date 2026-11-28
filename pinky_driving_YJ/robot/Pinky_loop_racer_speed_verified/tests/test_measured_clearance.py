import unittest
from pathlib import Path
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation,rollout
from validation.simulate import World
class MeasuredClearance(unittest.TestCase):
 def test_realized_clearance_not_future_rollout(self):
  c=Config();o=Observation(World([(-.4,-.15,.4,.15)]).scan([.2,0,0],c),c)
  now=o.check(np.zeros((1,3)))[2];future=o.check(rollout(.1,0,c,.1,horizon=1.))[2]
  self.assertGreater(now,future)
