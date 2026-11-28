"""Observed local corridor routing. Guidance only; swept checks remain authoritative."""
import heapq,math
import numpy as np

_STEP=.025;_XS=np.arange(-.05,.626,_STEP);_YS=np.arange(-.60,.601,_STEP)
_XX,_YY=np.meshgrid(_XS,_YS);_PTS=np.column_stack((_XX.ravel(),_YY.ravel()))

def local_guide(obs):
 step=_STEP;xs=_XS;ys=_YS;xx=_XX;pts=_PTS
 visible=obs.visible(pts)
 if len(obs.hits):
  # Circular guidance footprint, exact rectangular safety remains downstream.
  # Only still-visible cells need the test, and hits farther than the radius
  # from the whole grid can never fail it, so both are skipped (same result).
  limit=(obs.cfg.width/2+obs.pad+.025)**2;r=math.sqrt(limit)+1e-6;h=obs.hits
  h=h[(h[:,0]>=xs[0]-r)&(h[:,0]<=xs[-1]+r)&(h[:,1]>=ys[0]-r)&(h[:,1]<=ys[-1]+r)]
  idx=np.flatnonzero(visible)
  if len(h) and len(idx):
   keep=np.ones(len(idx),bool);sub=pts[idx]
   for chunk in np.array_split(h,max(1,len(h)//120)):
    keep&=np.min(np.sum((sub[:,None,:]-chunk[None,:,:])**2,axis=2),axis=1)>limit
   visible[idx]=keep
 free=visible.reshape(xx.shape);start=(int(np.argmin(abs(ys))),int(np.argmin(abs(xs))))
 free[start]=True;dist={start:0.};parent={};queue=[(0.,start)]
 # Same Dijkstra, same neighbour order and costs; plain lists instead of numpy
 # scalar indexing and a precomputed step cost (bit-identical distances).
 fr=free.tolist();H=len(ys);W=len(xs);pop=heapq.heappop;push=heapq.heappush;get=dist.get
 moves=[(dy,dx,step*math.hypot(dx,dy)) for dy,dx in [(0,1),(0,-1),(1,0),(-1,0),(1,1),(-1,1),(1,-1),(-1,-1)]]
 while queue:
  d,u=pop(queue)
  if d!=dist[u] or d>.7:continue
  u0,u1=u
  for dy,dx,cost in moves:
   a=u0+dy;b=u1+dx
   if not(0<=a<H and 0<=b<W) or not fr[a][b]:continue
   if dx and dy and not(fr[u0][b] and fr[a][u1]):continue
   v=(a,b);nd=d+cost
   if nd<get(v,1e9):dist[v]=nd;parent[v]=u;push(queue,(nd,v))
 candidates=[v for v,d in dist.items() if .25<d<.65 and xs[v[1]]>.02]
 if not candidates:return None
 target=max(candidates,key=lambda v:dist[v]+.45*xs[v[1]]-.05*abs(ys[v[0]]))
 route=[target]
 while route[-1]!=start:route.append(parent[route[-1]])
 route.reverse();j=next((i for i,v in enumerate(route) if dist[v]>=.18),len(route)-1)
 far=next((v for v in route if dist[v]>=.36),route[-1])
 obs.route_preview=np.array([xs[far[1]],ys[far[0]]])
 return np.array([xs[route[j][1]],ys[route[j][0]]])
