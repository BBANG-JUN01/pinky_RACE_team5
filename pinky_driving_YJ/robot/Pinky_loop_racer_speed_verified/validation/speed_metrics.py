import json,numpy as np
from pathlib import Path
root=Path(__file__).resolve().parent
out={}
for name in ['straight25_preview','speed25_preview','speed25_finish_adapted','learning10_preview','obstacle25']:
 p=root/(name+'.json')
 if not p.exists():continue
 d=json.loads(p.read_text());tr=d['trace']
 # run() and loop_test() both store time,x,y,yaw,v,w,reason.
 a=np.array([r[:6] for r in tr],float);v=a[:,4];m=v[10:]<.005
 out[name]=dict(collision=d['collision'],stops=int(np.sum(m&~np.r_[False,m[:-1]])),max_speed=float(v.max()),seconds_at_025=float((v>=.249).sum()*.1),low_speed_seconds=float((v<.03).sum()*.1),max_deceleration=float(max(0.,-np.diff(v).min()/.1)),reason_counts=d['reasons'])
 if 'events' in d:
  out[name]['lap_seconds']=[e['seconds'] for e in d['events'] if e['event']=='LAP_COMPLETE']
  out[name]['best_history']=[e.get('reference_seconds') for e in d['events'] if e['event']=='LAP_COMPLETE']
  out[name]['saved']=d['reference_saved'];out[name]['reloaded']=d['reference_reloaded']
(root/'speed_metrics.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
