"""Forward arc search with reference guidance and a separate final command check."""
from dataclasses import dataclass
import math,time
import numpy as np
from .sensing import rollout
from .local_route import local_guide

@dataclass
class Plan:
    v: float=0.
    w: float=0.
    reason: str='NO_PATH'
    clearance: float=0.
    candidates: int=0
    ms: float=0.
    matched: bool=False

def visible_reach(obs,angle,origin=(0.,0.)):
    """Ranking only: observed width along exit bearing; swept checks remain authoritative."""
    distances=np.linspace(.04,.50,24)
    offsets=np.array([-.5*obs.cfg.width-obs.pad,0.,.5*obs.cfg.width+obs.pad])
    x=np.repeat(distances,3);y=np.tile(offsets,len(distances))
    c,s=math.cos(angle),math.sin(angle)
    pts=np.column_stack((origin[0]+c*x-s*y,origin[1]+s*x+c*y))
    valid=obs.visible(pts).reshape(-1,3).all(axis=1)
    bad=np.flatnonzero(~valid)
    return float(distances[bad[0]-1]) if len(bad) and bad[0]>0 else (0. if len(bad) else .50)

# Wall-gap bonus (field test 11-27): with the original .12 weight the planner hugged the
# walls at 1.4-2 cm in the tight corner, so the momentum check (1 cm) braked to zero for a
# cycle about once a lap ("jerk and stop"). A stronger bonus up to 3 cm keeps a little
# room in corners; the 1 cm hard clearance is unchanged.
CLEAR_W, CLEAR_SAT = .6, .03
# Turn-rate change penalty (was .025): on the start straight the choice flipped between
# w=0 and w=-0.29 every few cycles ("dancing"); a larger penalty keeps the previous arc
# unless another one is clearly better.
SMOOTH_W = .06

class Planner:
    def __init__(self,cfg):self.cfg=cfg;self.last=(0.,0.)
    def plan(self,obs,measured,cap,guide=None,weight=.2):
        started=time.monotonic();cfg=self.cfg;checked=0
        latency=cfg.reaction_time+obs.age
        # Existing momentum must be stoppable before any new candidate is used.
        momentum=rollout(*measured,cfg,latency,horizon=latency)
        ok,reason,gap=obs.check(momentum)
        # Field test 11-27: in the tight corner the current arc came within ~1.4 cm and this
        # braked to zero for a cycle (the remaining small "jerk"). If the momentum still keeps
        # the guard's last-resort pad, plan on: every candidate below must keep the full 1 cm.
        if not ok and not (reason=='OBSTACLE' and gap>getattr(cfg,'guard_clearance',cfg.clearance)+.003):
            return Plan(reason='BRAKING_'+reason,clearance=gap)
        cap=max(0.,min(cap,cfg.max_speed))
        narrow=getattr(obs,'narrow',None)
        if narrow is not None:
            cap=min(cap,.04)
            guide=np.array([.16,narrow['offset']+.16*narrow['slope']])
        if cap<.02:return Plan(reason='SPEED_LIMIT_ZERO')
        local=local_guide(obs)
        if guide is None:guide=local
        # weight .2 is the original blend (1-.2 == .8 exactly); a learned line uses more.
        elif local is not None:guide=(1-weight)*local+weight*np.asarray(guide)
        preview=getattr(obs,'route_preview',None)
        # Allow 0.25 on visible straight space; reserve steering/braking time
        # before the near tracking point reaches a bend.
        # Bend cap 0.14; inside the DRS zone the node raises it (user 11-27: keep it faster
        # into and through the corner).
        bend_cap=getattr(self,'corner_cap',.14)
        if preview is not None and abs(math.atan2(preview[1],preview[0]))>.15:
            cap=min(cap,bend_cap)
        elif visible_reach(obs,0.)<.30:cap=min(cap,bend_cap)
        base_curvature=0.
        if guide is not None and guide[0]>.01:base_curvature=2*guide[1]/max(float(guide@guide),.01)
        # Progressive finer line adjustments around the remembered path.
        curvatures=list(dict.fromkeys([base_curvature,base_curvature-1.5,base_curvature+1.5,
                                      -28.,-20.,-14.,-10.,-7.,-4.,-2.,0.,2.,4.,7.,10.,14.,20.,28.]))
        candidates=[]
        for k in curvatures:
            limit=min(cap,cfg.max_omega/max(abs(k),1e-6),
                      math.sqrt(cfg.lateral_acceleration/max(abs(k),1e-6)),
                      cfg.wheel_speed/(1+abs(k)*cfg.wheel_separation/2))
            for factor in (1.,.70,.40):
                v=limit*factor
                if v<.025:continue
                candidates.append((v,v*k))
        # Reference and the previous curvature get first consideration.
        candidates.sort(key=lambda p:(abs(p[1]/p[0]-base_curvature)*.02-p[0]))
        best=None
        # Upper bound of the score below: reach<=.50, alignment<=0, gap term<=CLEAR_W*CLEAR_SAT,
        # tie-break<=.0002. A candidate whose bound is below the current best can never
        # be selected, so its (expensive) safety check is skipped. Same choice as
        # checking it; it is still counted so the reported candidate count is unchanged.
        last_w=self.last[1]
        for v,w in candidates:
            if checked>=64:break
            if best is not None and .40*.50+3*v-SMOOTH_W*abs(w-last_w)-.015*abs(w)+CLEAR_W*CLEAR_SAT+.0002+1e-9<best[0]:
                checked+=1;continue
            path=rollout(v,w,cfg,latency,horizon=max(.55,min(1.0,.16/max(v,.04))))
            # Everything in the score except the gap term is known before the safety
            # check, so the bound can be tightened with the real reach and alignment.
            # (Only worth it once there is a best to compare against.)
            def terms():
                alignment=0.
                if guide is not None:
                    endpoint=path[min(len(path)-1,int(len(path)*.6)),:2]
                    alignment=-2.*float(np.linalg.norm(endpoint-guide))
                preview=path[min(len(path)-1,max(1,len(path)//2))]
                return alignment,visible_reach(obs,preview[2],preview[:2])
            if best is not None:
                alignment,reach=terms()
                if .40*reach+3*v-SMOOTH_W*abs(w-last_w)-.015*abs(w)+alignment+CLEAR_W*CLEAR_SAT+.0002+1e-9<best[0]:
                    checked+=1;continue
            ok,why,gap=obs.check(path);checked+=1
            if not ok:continue
            if best is None:alignment,reach=terms()
            # Clearance bonus saturates at 3cm: no incentive to leave huge wall gaps.
            score=.40*reach+3*v-SMOOTH_W*abs(w-self.last[1])-.015*abs(w)+CLEAR_W*min(CLEAR_SAT,gap)+alignment
            score+=.0002 if w<0 else 0. # clockwise tie-break only, not a direction guarantee
            if best is None or score>best[0]:best=(score,v,w,gap)
        elapsed=(time.monotonic()-started)*1000
        if best is not None:
            self.last=best[1:3]
            return Plan(best[1],best[2],'DRIVE',best[3],checked,elapsed,guide is not None)
        # Corner recovery can rotate, but cannot reverse or turn 180 in one step.
        for w in (-.5,.5):
            path=rollout(0.,w,cfg,latency,horizon=.35)
            ok,why,gap=obs.check(path)
            if ok:
                self.last=(0.,w)
                return Plan(0.,w,'TURN',gap,checked,elapsed)
        self.last=(0.,0.)
        return Plan(reason='NO_OBSERVED_SAFE_PATH',clearance=gap,candidates=checked,ms=elapsed)

def slew(previous,target,dt,cfg):
    dt=min(.05,max(0.,dt));v,w=previous;tv,tw=target
    dv=(cfg.acceleration if tv>v else cfg.braking)*dt
    v+=float(np.clip(tv-v,-dv,dv))
    w+=float(np.clip(tw-w,-cfg.angular_acceleration*dt,cfg.angular_acceleration*dt))
    factor=max(1.,(abs(v)+abs(w)*cfg.wheel_separation/2)/cfg.wheel_speed,
               abs(w)/cfg.max_omega,v/cfg.max_speed,
               math.sqrt(abs(v*w)/cfg.lateral_acceleration))
    return max(0.,v/factor),w/factor


def heading_guard(plan,track_dir,obs,cfg,limit=.9,turn_w=.5):
    """Field 11-27: avoiding a figure/parked Pinky the car kept turning away from the
    driving direction and ended facing a wall. track_dir: bearing [rad] of the learned
    path ahead in the robot frame (None = unknown). Once we are more than `limit` off it,
    a plan that turns further away is replaced by a turn back toward it (if that pivot
    is safe), else a hold. Plans that turn back, or keep heading, pass unchanged."""
    if track_dir is None or plan.reason not in ('DRIVE','TURN') or abs(track_dir)<=limit:
        return plan
    if plan.w*track_dir>0 or abs(plan.w)<1e-6 and plan.v<.03:
        return plan
    w=math.copysign(turn_w,track_dir)
    ok,_,gap=obs.check(rollout(0.,w,cfg,cfg.reaction_time,horizon=.35))
    if ok:
        return Plan(0.,w,'HEADING_GUARD_TURN',gap,plan.candidates,plan.ms,plan.matched)
    return Plan(reason='HEADING_GUARD_HOLD',clearance=plan.clearance,candidates=plan.candidates,ms=plan.ms)
