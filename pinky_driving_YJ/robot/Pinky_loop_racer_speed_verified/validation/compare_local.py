import json,numpy as np
from pathlib import Path
root=Path(__file__).resolve().parent;out={}
for name in ['current_complex25','release_complex','localroute_complex','localroute_seed42','localroute_margin']:
 p=root/(name+'.json')
 if not p.exists():continue
 d=json.loads(p.read_text());v=np.array([r[4] for r in d['trace']]);m=v[10:]<.005
 out[name]=dict(completed=d['completed'],collision=d['collision'],seconds=d['seconds'],stops=int(np.sum(m&~np.r_[False,m[:-1]])),stop_duration_s=round(float(m.sum()*.1),2),brake_ticks=sum(n for k,n in d['reasons'].items() if k!='DRIVE'))
(root/'localroute_comparison.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
