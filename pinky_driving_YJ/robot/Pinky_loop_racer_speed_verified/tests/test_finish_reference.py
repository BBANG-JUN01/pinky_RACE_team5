import unittest,math,numpy as np
from pinky_loop_racer.lap_observer import LapObserver
from pinky_loop_racer.config import Config
class FinishReference(unittest.TestCase):
 def test_verified_crossing_updates_scan_not_start_plane(self):
  m=LapObserver(Config())
  for i in range(168):
   t=i*2*math.pi/160
   e=m.update([math.cos(t),-math.sin(t),-t-math.pi/2],[1.1 if i>155 else 1.]*72,None,i*.2,.1,.05,'DRIVE',False,i)
   if e and e['event']=='LAP_COMPLETE':break
  self.assertEqual(m.laps,1);self.assertAlmostEqual(m.scan_anchor[0],1.1)
  np.testing.assert_allclose(m.anchor,[1,0,-math.pi/2])
