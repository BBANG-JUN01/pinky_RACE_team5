"""Bounded scan-to-scan correction of wheel odometry, not global SLAM."""
import numpy as np
from scipy.spatial import cKDTree
from .geometry import transform,compose,relative,wrap

class LocalOdometry:
    def __init__(self):self.pose=np.zeros(3);self.last_wheel=None;self.previous=None;self.quality=0.;self.reset_detected=False
    def update(self,wheel,hits):
        self.reset_detected=False
        if not np.all(np.isfinite(wheel)):raise ValueError("NONFINITE_ODOM_POSE")
        if self.last_wheel is None:
            self.last_wheel=np.asarray(wheel);self.previous=hits[::3].copy();return self.pose.copy()
        delta=relative(wheel,self.last_wheel)
        self.last_wheel=np.asarray(wheel)
        if np.linalg.norm(delta[:2])>.25 or abs(delta[2])>.6:
            self.reset_detected=True;self.previous=None;self.quality=0.;return self.pose.copy()
        estimate=delta.copy();source=hits[::3]
        self.quality=0.
        if self.previous is not None and len(source)>=30 and len(self.previous)>=30:
            tree=cKDTree(self.previous)
            for _ in range(4):
                moved=transform(source,estimate);distance,idx=tree.query(moved)
                good=distance<.07
                if np.count_nonzero(good)<30:break
                a=moved[good];b=self.previous[idx[good]]
                cutoff=np.quantile(distance[good],.8);keep=distance[good]<=cutoff
                a,b=a[keep],b[keep]
                ac,bc=a.mean(axis=0),b.mean(axis=0)
                u,_,vt=np.linalg.svd((a-ac).T@(b-bc));r=vt.T@u.T
                if np.linalg.det(r)<0:vt[-1]*=-1;r=vt.T@u.T
                translation=bc-r@ac
                correction=np.array([*translation,np.arctan2(r[1,0],r[0,0])])
                estimate=compose(correction,estimate)
            distance,_=tree.query(transform(source,estimate))
            fraction=float(np.mean(distance<.04));loss=float(np.median(np.minimum(distance,.2)))
            diff=relative(estimate,delta)
            if fraction>.6 and loss<.025 and np.linalg.norm(diff[:2])<.025 and abs(diff[2])<.08:
                # Use a bounded blend; do not let a symmetric corridor dictate yaw.
                delta[:2]=.65*delta[:2]+.35*estimate[:2]
                delta[2]=wrap(delta[2]+.25*wrap(estimate[2]-delta[2]))
                self.quality=fraction
        self.pose=compose(self.pose,delta);self.previous=source.copy()
        return self.pose.copy()


def icp(source,target,estimate,iterations=10,gate=.10):
    """Point-to-point ICP: pose of the `source` frame in the `target` frame.
    Returns (pose, inlier_fraction, median_residual). Same trimmed SVD step as LocalOdometry."""
    estimate=np.asarray(estimate,float).copy()
    if len(source)<30 or len(target)<30:return estimate,0.,1.
    tree=cKDTree(target)
    for _ in range(iterations):
        moved=transform(source,estimate);distance,idx=tree.query(moved)
        good=distance<gate
        if np.count_nonzero(good)<30:break
        a=moved[good];b=target[idx[good]]
        cutoff=np.quantile(distance[good],.8);keep=distance[good]<=cutoff;a,b=a[keep],b[keep]
        ac,bc=a.mean(axis=0),b.mean(axis=0)
        u,_,vt=np.linalg.svd((a-ac).T@(b-bc));r=vt.T@u.T
        if np.linalg.det(r)<0:vt[-1]*=-1;r=vt.T@u.T
        correction=np.array([*(bc-r@ac),np.arctan2(r[1,0],r[0,0])])
        estimate=compose(correction,estimate)
    distance,_=tree.query(transform(source,estimate))
    return estimate,float(np.mean(distance<.04)),float(np.median(np.minimum(distance,.2)))
