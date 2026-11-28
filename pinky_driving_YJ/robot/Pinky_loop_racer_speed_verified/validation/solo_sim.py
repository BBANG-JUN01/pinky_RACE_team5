"""Closed-loop check of the solo race logic: ray-cast lidar, planner + SoloDriver,
opponent driving straight at 0.06-0.08 m/s. Prints min robot gap / wall gap and when
we passed. Run: OPENBLAS_NUM_THREADS=1 python3 validation/solo_sim.py"""
import sys,math,numpy as np
import os;root=sys.argv[1] if len(sys.argv)>1 else os.path.dirname(os.path.dirname(os.path.abspath(__file__)));sys.path.insert(0,root);sys.path.insert(0,root+'/tests')
import fake_ros;fake_ros.install()
from test_solo import scan_of,box,corridor
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Observation
from pinky_loop_racer.planning import Planner
from pinky_loop_racer.solo import SoloDriver
from pinky_loop_racer.geometry import advance
def rect(cx,cy,yaw=0.,L=.125,W=.12,front=None,rear=None):
    hx=L/2;hy=W/2
    c=np.array([[hx,hy],[hx,-hy],[-hx,-hy],[-hx,hy]]);R=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    return c@R.T+[cx,cy]
def seg_dist(P,Q):
    # min distance between two convex polygons (sampled edges)
    def edges(A):return np.vstack([A[i]+(A[(i+1)%4]-A[i])*np.linspace(0,1,40)[:,None] for i in range(4)])
    a,b=edges(P),edges(Q);return float(np.min(np.linalg.norm(a[:,None]-b[None],axis=2)))
def run(half,oy,ov,T=14.,corner=False,label=''):
    cfg=Config(solo=True);pl=Planner(cfg);drv=SoloDriver(cfg)
    ego=np.array([0.,0.,0.]);v,w=.12,0.;opp=np.array([.55,oy])
    states=[];ming=9;minwall=9;passed=None
    for k in range(int(T/.1)):
        t=k*.1
        # world segments in ego frame
        c,s=math.cos(ego[2]),math.sin(ego[2])
        def tf(p):d=np.asarray(p)-ego[:2];return (c*d[0]+s*d[1],-s*d[0]+c*d[1])
        oc=opp+[0.,0.]
        segsw=[((-1,half),(6,half)),((-1,-half),(6,-half))]
        bx=rect(oc[0]+.0225,oc[1])  # body centre: opponent 'front .04 rear .085' like ours
        segsw+=[(tuple(bx[i]),tuple(bx[(i+1)%4])) for i in range(4)]
        segs=[(tf(a),tf(b)) for a,b in segsw]
        obs=Observation(scan_of(segs,cfg),cfg,(v,w),0.)
        d=drv.step(obs,ego,t,v,.15,True,corner)
        if len(d.extra_hits):obs.hits=np.vstack((obs.hits,d.extra_hits))
        cap=min(.15,d.cap) if d.state in('FOLLOW','OVERTAKE','ABORT') else .15
        p=pl.plan(obs,(v,w),cap,d.guide,d.weight if d.guide is not None else .2)
        states.append(d.state[0])
        v,w=p.v,p.w
        ego=advance(ego,v,w,.1);opp=opp+[ov*.1,0.]
        eb=rect(ego[0]-(.085-.04)/2,ego[1],ego[2],L=.125)
        # body centre of ours: front .04 rear .085 -> centre offset -0.0225
        eb=rect(ego[0]+math.cos(ego[2])*-.0225,ego[1]+math.sin(ego[2])*-.0225,ego[2])
        ob=rect(opp[0]+.0225,opp[1])
        ming=min(ming,seg_dist(eb,ob))
        minwall=min(minwall,half-np.max(np.abs(eb[:,1])))
        if passed is None and ego[0]-.085>opp[0]+.04+.06:passed=round(t,1)
    print(f"{label:28s} min robot gap {ming*100:5.1f} cm, min wall gap {minwall*100:5.1f} cm, passed at {passed}s, ego x={ego[0]:.2f} opp x={opp[0]:.2f}  states {''.join(states)}")
run(.20,.07,.08,label='40cm straight, opp left')
run(.20,0.0,.08,label='40cm straight, opp centre')
run(.15,0.0,.08,label='30cm corridor, opp centre')
run(.18,.11,.06,label='36cm, opp outside, corner',corner=True)
