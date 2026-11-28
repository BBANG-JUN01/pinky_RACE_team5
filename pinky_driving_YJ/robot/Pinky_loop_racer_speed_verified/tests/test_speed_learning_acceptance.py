import unittest,tempfile
from test_experience import lap
from pinky_loop_racer.config import Config
from pinky_loop_racer.experience import Experience
class Acceptance(unittest.TestCase):
 def test_validated_tight_segment_recorded_but_not_accelerated(self):
  with tempfile.TemporaryDirectory() as d:
   e=Experience(Config(memory_dir=d));a=lap()
   for r in a['records']:r['clearance']=.017
   e.accept(a);self.assertIsNotNone(e.data);self.assertFalse(e.trial);e.close()
 def test_insufficient_margin_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   e=Experience(Config(memory_dir=d));a=lap();a['records'][0]['clearance']=.014
   e.accept(a);self.assertIsNone(e.data);e.close()
