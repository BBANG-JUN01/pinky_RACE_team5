import json,numpy as np
from pathlib import Path
root=Path(__file__).resolve().parent
result={}
for name in ['current_complex25.json','release_complex.json']:
 p=root/name
 if not p.exists():continue
 d=json.loads(p.read_text());a=np.array([r[:6] for r in d['trace']],float);v=a[:,4];w=a[:,5];mask=v[10:]<.005
 result[name]=dict(completed=d['completed'],collision=d['collision'],seconds=d['seconds'],stop_samples=int(mask.sum()),stop_episodes=int(np.sum(mask&~np.r_[False,mask[:-1]])),low_speed_seconds=float(np.sum(v<.03)*.1),max_deceleration=float(max(0,-np.diff(v).min()/.1)),max_angular_change=float(np.abs(np.diff(w)).max()),hold_command_samples=sum(v for k,v in d['reasons'].items() if k!='DRIVE'))
(root/'continuity_metrics.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
