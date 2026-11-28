import tempfile,unittest,json
from pathlib import Path
from pinky_loop_racer.experience import ReferenceStore
class LatestStore(unittest.TestCase):
 def test_latest_snapshot_wins(self):
  with tempfile.TemporaryDirectory() as folder:
   p=Path(folder)/'ref.json';s=ReferenceStore(p)
   for i in range(100):s.submit({'revision':i})
   s.close();self.assertEqual(json.loads(p.read_text())['revision'],99)
