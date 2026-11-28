from dataclasses import dataclass
import math
import numpy as np
from .geometry import transform,inverse,advance,body_samples,body_distance,min_body_distance

@dataclass
class Scan:
    ranges: np.ndarray
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    stamp: float
    duration: float=0.

class Observation:
    def __init__(self,scan,cfg,velocity=(0.,0.),age=0.):
        self.scan=scan;self.cfg=cfg;self.age=max(0.,age)
        r=np.asarray(scan.ranges,float)
        if len(r)<90 or not np.isfinite(scan.angle_increment) or abs(scan.angle_increment)*(len(r)-1)<6.:
            raise ValueError('SCAN_GEOMETRY')
        self.valid=(np.isfinite(r)&(r>=scan.range_min)&(r<=scan.range_max))|np.isposinf(r)
        if self.valid.mean()<.85:raise ValueError('SCAN_COVERAGE')
        self.ranges=np.where(self.valid,np.minimum(r,min(scan.range_max,3.)),0.)
        angles=scan.angle_min+np.arange(len(r))*scan.angle_increment
        mount=np.array([cfg.laser_x,cfg.laser_y,cfg.laser_yaw])
        # Constant-twist scan age compensation. Extra margin covers model error.
        # Exact per-ray odom deskew is intentionally not claimed.
        elapsed=max(0.,self.age-max(0.,scan.duration)/2)
        moved=advance((0,0,0),*velocity,elapsed)
        from .geometry import relative
        self.mount=relative(mount,moved)
        finite=self.valid&np.isfinite(r)
        points=np.column_stack((r[finite]*np.cos(angles[finite]),r[finite]*np.sin(angles[finite])))
        self.hits=transform(points,self.mount)
        # Never remove valid close returns, even if they look like robot self-hits.
        self.uncertainty=min(.025,.5*cfg.acceleration*elapsed**2+.002)
        self.pad=cfg.clearance+self.uncertainty
        self.visibility_pad=.0015
        # Fine perimeter resolves narrow passages without the old uniform 9mm expansion.
        margin=self.pad+self.visibility_pad
        xs=np.linspace(-cfg.rear-margin,cfg.front+margin,math.ceil((cfg.front+cfg.rear+2*margin)/.002)+1)
        ys=np.linspace(-cfg.width/2-margin,cfg.width/2+margin,math.ceil((cfg.width+2*margin)/.002)+1)
        perimeter=np.vstack((np.column_stack((xs,np.full(len(xs),ys[0]))),
                             np.column_stack((xs,np.full(len(xs),ys[-1]))),
                             np.column_stack((np.full(len(ys),xs[0]),ys)),
                             np.column_stack((np.full(len(ys),xs[-1]),ys))))
        self.samples=np.vstack((body_samples(cfg,margin),perimeter))
        self.narrow=self.narrow_corridor()

    def narrow_corridor(self):
        """Conservative parallel-wall fit; a preference and speed cap, never a safety override."""
        lines=[]
        for sign in (-1,1):
            p=self.hits[(self.hits[:,0]>-.08)&(self.hits[:,0]<.35)&
                        (sign*self.hits[:,1]>.025)&(sign*self.hits[:,1]<.14)]
            if len(p)<8 or np.ptp(p[:,0])<.16:return None
            a,b=np.polyfit(p[:,0],p[:,1],1)
            if np.quantile(np.abs(p[:,1]-a*p[:,0]-b),.9)>.006:return None
            lines.append((a,b))
        (a0,b0),(a1,b1)=lines
        width=(b1-b0)/math.sqrt(1+((a0+a1)/2)**2)
        if abs(a0-a1)>.10 or max(abs(a0),abs(a1))>.35 or not self.cfg.width+.015<width<.20:return None
        return dict(width=float(width),slope=float((a0+a1)/2),offset=float((b0+b1)/2))

    def _ray_tables(self):
        """Per-ray-pair values reused by every visible() call of this scan.
        Same expressions as the original per-point code, so results are bit-identical."""
        t=getattr(self,'_rays',None)
        if t is None:
            r0=self.ranges;n=len(r0);nxt=(np.arange(n)+1)%n;r1=r0[nxt]
            step=abs(self.scan.angle_increment);num=r0*r1*math.sin(step)
            # Lower bound of the chord over the whole ray interval: the perpendicular
            # distance from the sensor to the segment, shrunk by 1e-9 for rounding.
            # A point closer than this passes the exact chord test without computing it.
            seg=np.sqrt(r0*r0+r1*r1-2*r0*r1*math.cos(step))
            safe=np.divide(num,seg,out=np.zeros(n),where=seg>1e-9)*(1-1e-9)
            t=self._rays=dict(r1=r1,pair=self.valid&self.valid[nxt],close=np.abs(r1-r0)<.025,
                              minr=np.minimum(r0,r1),num=num,safe=safe)
        return t

    def visible(self,points):
        q=inverse(points,self.mount);qx=q[:,0];qy=q[:,1]
        angle=np.arctan2(qy,qx)
        # == np.linalg.norm(q,axis=1): same sqrt(x*x+y*y), without the generic reduce.
        distance=np.sqrt(qx*qx+qy*qy)
        inc=self.scan.angle_increment;amin=self.scan.angle_min
        if inc>0 and -math.pi<=amin<=math.pi:
            # angle-amin lies in [-2pi,2pi]: same values numpy's float modulo returns
            # (fmod, then +2pi for negatives; exactly 2pi wraps to 0), much cheaper.
            d=angle-amin;two=2*math.pi
            delta=np.where(d<0,d+two,np.where(d>=two,d-two,d))
        else:
            delta=(angle-amin)%(2*math.pi) if inc>0 else -((amin-angle)%(2*math.pi))
        index=delta/inc;fl=np.floor(index);lo=fl.astype(int);hi=lo+1;n=len(self.ranges)
        cyclic=abs(abs(inc)*n-2*math.pi)<abs(inc)*1.2
        inside=(lo>=0)&(lo<n)&((hi<n)|cyclic)
        lo=np.clip(lo,0,n-1)
        t=self._ray_tables()
        # For inside points hi%n == (lo+1)%n, which is what the tables index.
        ok=inside&t['pair'][lo]
        close=t['close'][lo]
        bound=t['minr'][lo]
        if close.any():bound[close]=np.inf
        # Connect adjacent returns only across a small range change. At occlusion
        # edges retain the conservative minimum rather than inventing free space.
        sel=np.flatnonzero(ok&close&(distance>t['safe'][lo]))
        if len(sel):
            ls=lo[sel];step=abs(inc)
            fraction=np.clip(index[sel]-fl[sel],0.,1.)
            denominator=t['r1'][ls]*np.sin((1-fraction)*step)+self.ranges[ls]*np.sin(fraction*step)
            bound[sel]=np.divide(t['num'][ls],denominator,out=np.zeros(len(sel)),where=denominator>1e-12)
        return ok&(distance<=bound)

    def _min_clearance(self,poses):
        """Exact min of body_distance over all hits/poses. Far hits are skipped only
        when a nearer hit already proves they cannot be the minimum."""
        hits=self.hits
        if len(hits)==0:return np.inf
        cfg=self.cfg;R=math.hypot(max(cfg.front,cfg.rear),cfg.width/2);M=.40
        lo=poses[:,:2].min(axis=0)-M;hi=poses[:,:2].max(axis=0)+M
        near=(hits[:,0]>=lo[0])&(hits[:,0]<=hi[0])&(hits[:,1]>=lo[1])&(hits[:,1]<=hi[1])
        if near.any() and not near.all():
            d=min_body_distance(hits[near],poses,cfg)
            # Every skipped hit is >M from every pose centre, so its clearance is >M-R.
            if d<=M-R-1e-9:return d
        return min_body_distance(hits,poses,cfg)

    def check(self,poses,visibility=True):
        poses=np.atleast_2d(poses)
        dmin=self._min_clearance(poses)
        # Bound intermediate footprint motion from actual sample separation, not a fixed 4mm.
        if len(poses)>1:
            shifts=np.linalg.norm(np.diff(poses[:,:2],axis=0),axis=1)
            turns=np.abs(np.arctan2(np.sin(np.diff(poses[:,2])),np.cos(np.diff(poses[:,2]))))
            sweep_bound=.5*float(np.max(shifts+math.hypot(max(self.cfg.front,self.cfg.rear),self.cfg.width/2)*turns))
        else:sweep_bound=0.
        gap=float(min(5.,dmin))
        if dmin<=self.pad+sweep_bound:return False,'OBSTACLE',gap
        if visibility:
            x=self.samples[None,:,0];y=self.samples[None,:,1]
            xlo=-self.cfg.rear-self.pad-.009-1e-9;xhi=self.cfg.front+self.pad+self.visibility_pad+1e-9
            yhi=self.cfg.width/2+self.pad+self.visibility_pad+1e-9
            # Same all() over every swept sample. The far end (most often unobserved)
            # is tested first so a failing sweep is rejected without the whole path.
            split=max(0,len(poses)-8)
            for P in (poses[split:],poses[:split]):
                if not len(P):continue
                c=np.cos(P[:,2,None]);s=np.sin(P[:,2,None])
                pts=np.stack((c*x-s*y+P[:,0,None],s*x+c*y+P[:,1,None]),axis=-1).reshape(-1,2)
                # Existing occupied footprint is not newly swept space. Unknown REAR
                # clearance at start does not prevent moving away; hits remain checked.
                existing=(pts[:,0]>=xlo)&(pts[:,0]<=xhi)&(abs(pts[:,1])<=yhi)
                novel=pts[~existing]
                if len(novel) and not np.all(self.visible(novel)):
                    return False,'UNOBSERVED_SWEEP',gap
        return True,'CLEAR',gap

    def lateral_free(self,band=.05,cap=.6):
        """Free distance from the robot centre to the nearest return on the left / right,
        among returns within +-band of the robot's x. Used only to bound the learned line."""
        h=self.hits
        if len(h)==0:return cap,cap
        near=np.abs(h[:,0])<band
        ys=h[near,1]
        left=float(np.min(ys[ys>0])) if np.any(ys>0) else cap
        right=float(-np.max(ys[ys<0])) if np.any(ys<0) else cap
        return min(left,cap),min(right,cap)

    def fingerprint(self,n=36):
        cache=self.__dict__.setdefault('_fp',{})
        if n not in cache:cache[n]=chunk_medians(self.ranges,n)
        return cache[n].copy()

def chunk_medians(r,n):
    """== [np.median(x[x>0]) if np.any(x>0) else 0. for x in np.array_split(r,n)],
    computed for all chunks at once (sorted rows; even counts average the two middles)."""
    r=np.asarray(r,float)
    if not np.isfinite(r).all() or n<=0:
        return np.array([np.median(x[x>0]) if np.any(x>0) else 0. for x in np.array_split(r,n)])
    q,extra=divmod(len(r),n)
    sizes=np.full(n,q);sizes[:extra]+=1;starts=np.concatenate(([0],np.cumsum(sizes)[:-1]))
    width=int(sizes.max())
    if width==0:return np.zeros(n)
    col=np.arange(width);mask=col[None,:]<sizes[:,None]
    vals=r[np.minimum(starts[:,None]+col[None,:],len(r)-1)]
    vals=np.where(mask&(vals>0),vals,np.inf);vals.sort(axis=1)
    k=np.count_nonzero(np.isfinite(vals),axis=1);rows=np.arange(n)
    hi=vals[rows,np.maximum(k//2,0).clip(max=width-1)];lo=vals[rows,np.maximum((k-1)//2,0)]
    med=np.where(k%2==1,hi,(lo+hi)/2)
    return np.where(k>0,med,0.)

def rollout(v,w,cfg,latency,horizon=.7):
    """Constant-command preview plus braking, with dense swept-body samples.
    Scalar-float form of geometry.advance (same operations, no per-step arrays)."""
    dt=min(.04,.008/max(abs(v)+abs(w)*math.hypot(max(cfg.front,cfg.rear),cfg.width/2),.01))
    total=max(horizon,latency)
    out=[(0.,0.,0.)];px=py=pa=0.
    sin,cos,atan2=math.sin,math.cos,math.atan2
    def step(vv,ww):
        nonlocal px,py,pa
        if abs(ww)<1e-8:px,py=px+vv*dt*cos(pa),py+vv*dt*sin(pa)
        else:
            b=pa+ww*dt
            px,py,pa=px+vv/ww*(sin(b)-sin(pa)),py-vv/ww*(cos(b)-cos(pa)),atan2(sin(b),cos(b))
        out.append((px,py,pa))
    for _ in range(math.ceil(total/dt)):step(v,w)
    speed=abs(v);turn=abs(w)
    # Reduce v/w by the same factor to preserve curvature while braking.
    stop_time=max(speed/cfg.braking,turn/cfg.angular_acceleration,.001)
    steps=math.ceil(stop_time/dt)
    for i in range(steps):
        factor=max(0.,1-(i+.5)*dt/stop_time)
        step(v*factor,w*factor)
    return np.array(out,dtype=float)
