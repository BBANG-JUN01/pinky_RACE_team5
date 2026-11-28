"""Replay old failed closed-loop poses through new lap detector with generated scans."""
import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from validation.simulate import World
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation
from pinky_loop_racer.lap_observer import LapObserver
w=World([(-.15,-.15,1.15,.15),(.85,-1.15,1.15,.15),(-.15,-1.15,1.15,-.85),(-.15,-1.15,.15,.15)])
c=Config();m=LapObserver(c);events=[]
d=json.loads(Path('validation/loop_results.json').read_text())
for i,row in enumerate(d['trace']):
 t,*rest=row;p=rest[:3];scan=Observation(w.scan(p,c),c).fingerprint(72)
 e=m.update(p,scan,None,t,.1,.05,'DRIVE',False,i)
 if e:events.append(e)
result=dict(laps=m.laps,events=events,status=m.status())
Path('validation/replayed_lap_retry.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
