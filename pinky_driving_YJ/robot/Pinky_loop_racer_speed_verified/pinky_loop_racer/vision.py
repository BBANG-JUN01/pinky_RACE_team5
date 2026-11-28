"""Camera appearance and conservative optical expansion cue. No object classifier."""
import numpy as np
from PIL import Image

def gray_small(image):
    return np.asarray(Image.fromarray(np.asarray(image,dtype=np.uint8)).convert('L').resize((96,72)),float)/255.

def descriptor(gray):
    thumb=np.asarray(Image.fromarray((np.clip(gray,0,1)*255).astype('uint8')).resize((16,12)),float)/255
    d=thumb.ravel()-thumb.mean();n=np.linalg.norm(d)
    if n<.25:return None
    return (d/n).tolist()

def similarity(a,b):
    if a is None or b is None:return None
    a,b=np.asarray(a),np.asarray(b)
    if a.shape!=b.shape or not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):return None
    return float(a@b/max(np.linalg.norm(a)*np.linalg.norm(b),1e-9))

class CameraFeatures:
    def __init__(self):self.previous=None;self.time=None
    def update(self,image,now):
        g=gray_small(image);desc=descriptor(g);expansion=0.;tracked=0
        if self.previous is not None and .04<now-self.time<.6:
            vectors=[];positions=[]
            for y in range(16,58,10):
                for x in range(16,82,11):
                    patch=self.previous[y-3:y+4,x-3:x+4]
                    if patch.std()<.035:continue
                    scores=[]
                    for dy in range(-4,5):
                        for dx in range(-4,5):
                            q=g[y+dy-3:y+dy+4,x+dx-3:x+dx+4]
                            scores.append((float(np.mean(abs(patch-q))),dx,dy))
                    scores.sort();best=scores[0]
                    # Reject poor matches; this is a risk cue, not depth measurement.
                    if best[0]>.10 or best[0]>.9*scores[1][0]:continue
                    vectors.append([best[1],best[2]]);positions.append([x-48,y-36])
            tracked=len(vectors)
            if tracked>=8:
                flow=np.asarray(vectors,float);flow-=np.median(flow,axis=0)
                pos=np.asarray(positions,float);r2=np.sum(pos*pos,axis=1)
                rates=np.sum(flow*pos,axis=1)/np.maximum(r2,100)/(now-self.time)
                expansion=max(0.,float(np.median(rates)))
        self.previous=g;self.time=now
        return dict(descriptor=desc,texture_valid=desc is not None,tracked=tracked,
                    expansion_per_s=expansion,looming=tracked>=8 and expansion>.6)
