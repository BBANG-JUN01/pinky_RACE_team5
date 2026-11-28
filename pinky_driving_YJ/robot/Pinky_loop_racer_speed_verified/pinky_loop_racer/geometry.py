import math
import numpy as np

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def rot(a):return np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
def transform(points,pose):return np.asarray(points)@rot(pose[2]).T+np.asarray(pose[:2])
def inverse(points,pose):return (np.asarray(points)-np.asarray(pose[:2]))@rot(pose[2])
def compose(a,b):
    xy=transform(np.array([b[:2]]),a)[0]
    return np.array([xy[0],xy[1],wrap(a[2]+b[2])])
def relative(a,b):
    xy=inverse(np.array([a[:2]]),b)[0]
    return np.array([xy[0],xy[1],wrap(a[2]-b[2])])
def advance(pose,v,w,dt):
    a=pose[2]
    if abs(w)<1e-8:return np.array([pose[0]+v*dt*math.cos(a),pose[1]+v*dt*math.sin(a),a])
    return np.array([pose[0]+v/w*(math.sin(a+w*dt)-math.sin(a)),
                     pose[1]-v/w*(math.cos(a+w*dt)-math.cos(a)),wrap(a+w*dt)])
def body_distance(points,poses,cfg):
    """Euclidean point-to-physical-rectangle clearance. Negative means inside."""
    pts=np.asarray(points);p=np.atleast_2d(poses)
    if len(pts)==0:return np.full(len(p),np.inf)
    dx=pts[None,:,0]-p[:,None,0];dy=pts[None,:,1]-p[:,None,1]
    c=np.cos(p[:,2,None]);s=np.sin(p[:,2,None])
    x=c*dx+s*dy;y=-s*dx+c*dy
    outside_x=np.maximum(np.maximum(-cfg.rear-x,x-cfg.front),0)
    outside_y=np.maximum(np.abs(y)-cfg.width/2,0)
    dist=np.hypot(outside_x,outside_y)
    inside=(x>=-cfg.rear)&(x<=cfg.front)&(abs(y)<=cfg.width/2)
    dist[inside]=-1e-6
    return np.min(dist,axis=1)

def min_body_distance(points,poses,cfg):
    """== float(np.min(body_distance(points,poses,cfg))), with less work per element.
    inside <=> both outside terms are exactly 0 (float subtraction is exact in sign),
    and hypot is evaluated only where the squared distance is within 1e-9 of the min."""
    pts=np.asarray(points);p=np.atleast_2d(poses)
    if len(pts)==0:return float('inf')
    dx=pts[None,:,0]-p[:,None,0];dy=pts[None,:,1]-p[:,None,1]
    c=np.cos(p[:,2,None]);s=np.sin(p[:,2,None])
    x=c*dx+s*dy;y=-s*dx+c*dy
    ox=np.maximum(np.maximum(-cfg.rear-x,x-cfg.front),0)
    oy=np.maximum(np.abs(y)-cfg.width/2,0)
    s2=ox*ox+oy*oy;m=float(s2.min())
    if m==0.:return -1e-6
    near=s2<=m*(1+1e-9)
    return float(np.min(np.hypot(ox[near],oy[near])))

def body_samples(cfg,pad):
    xs=np.linspace(-cfg.rear-pad,cfg.front+pad,math.ceil((cfg.front+cfg.rear+2*pad)/.012)+1)
    ys=np.linspace(-cfg.width/2-pad,cfg.width/2+pad,math.ceil((cfg.width+2*pad)/.012)+1)
    return np.array([[x,y] for x in xs for y in ys])
