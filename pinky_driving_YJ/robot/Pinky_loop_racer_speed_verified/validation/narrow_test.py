from simulate import *
import argparse
p=argparse.ArgumentParser();p.add_argument('--output',default='validation/narrow25.json');p.add_argument('--width',type=float,default=.25);p.add_argument('--cap',type=float,default=.22);args=p.parse_args()
results=[]
for name,(rects,goal) in scenarios(args.width).items():
 r=run(name,rects,goal,args.width,600,True,args.cap,.1)
 results.append(r);print(json.dumps({k:v for k,v in r.items() if k!='trace'}),flush=True)
 Path(args.output).write_text(json.dumps(results,indent=2))
