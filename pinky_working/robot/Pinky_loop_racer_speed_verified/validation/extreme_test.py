from simulate import *
results=[]
for name,width,age,obstacle in [('left90',.18,0.,False),('hairpin',.22,.1,False),('right_left_S',.30,.3,False),('straight',.30,.1,True)]:
    rects,goal=scenarios(width)[name]
    r=run(name,rects,None if obstacle else goal,width,600,True,.22,age,obstacle)
    results.append(r);print(json.dumps({k:v for k,v in r.items() if k!='trace'}),flush=True)
    Path('validation/extreme.json').write_text(json.dumps(results,indent=2))
