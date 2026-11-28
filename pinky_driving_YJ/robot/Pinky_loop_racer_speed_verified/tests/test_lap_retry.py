import math,unittest
from pinky_loop_racer.lap_observer import LapObserver
from pinky_loop_racer.config import Config
class Retry(unittest.TestCase):
 def test_missed_first_finish_recovers(self):
  m=LapObserver(Config());events=[]
  for i in range(510):
   t=i*2*math.pi/160
   # First start crossing has a transient occlusion, clear on the next tour.
   scan=[2.]*72 if 150<=i<=180 else [1.]*72
   e=m.update([math.cos(t),-math.sin(t),-t-math.pi/2],scan,None,i*.2,.1,.05,'DRIVE',False,i)
   if e:events.append(e)
  self.assertTrue(any(e.get('reason')=='MISSED_FINISH_RETRY' for e in events))
  self.assertGreaterEqual(m.laps,1)
  self.assertLess(m.last['seconds'],40)
 def test_no_count_without_scan_evidence(self):
  m=LapObserver(Config())
  for i in range(510):
   t=i*2*math.pi/160
   m.update([math.cos(t),-math.sin(t),-t-math.pi/2],[1.]*72 if i==0 else [3.]*72,None,i*.2,.1,.05,'DRIVE',False,i)
  self.assertEqual(m.laps,0)
