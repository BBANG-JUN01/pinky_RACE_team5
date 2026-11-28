import json, math, sys, numpy as np, yaml
from PIL import Image
from scipy import ndimage
md, f = sys.argv[1], sys.argv[2]; m=yaml.safe_load(open(md+'/map.yaml'))
img=np.array(Image.open(md+'/'+m['image']))[::-1]; res=m['resolution']; org=m['origin']
D=ndimage.distance_transform_edt(img>=100)*res
sc=json.load(open(f))[-1]; r=np.array(sc['r']); a=sc['amin']+np.arange(len(r))*sc['inc']; ok=(r>0.05)&(r<2.5); r,a=r[ok][::2],a[ok][::2]
def sc_(x,y,th):
    X=x+r*np.cos(a+th); Y=y+r*np.sin(a+th); I=((Y-org[1])/res).astype(int); J=((X-org[0])/res).astype(int)
    v=(I>=0)&(I<D.shape[0])&(J>=0)&(J<D.shape[1]); d=np.full(len(r),1.0); d[v]=D[I[v],J[v]]; return (d<0.04).mean()
res_=[]
for x in np.arange(-0.6,1.2,0.03):
  for y in np.arange(-0.6,0.5,0.03):
    if img[int((y-org[1])/res),int((x-org[0])/res)]!=254: continue
    for th in np.radians(np.arange(0,360,5)):
        res_.append((sc_(x,y,th),x,y,th))
res_.sort(reverse=True)
for s,x,y,th in res_[:4]:
    b=(s,x,y,th)
    for x2 in np.arange(x-0.03,x+0.031,0.01):
      for y2 in np.arange(y-0.03,y+0.031,0.01):
        for t2 in np.radians(np.arange(math.degrees(th)-4,math.degrees(th)+4.1,1)):
          s2=sc_(x2,y2,t2)
          if s2>b[0]: b=(s2,x2,y2,t2)
    s,x,y,th=b; yb=th-math.pi; print('%.3f %.3f %.1f %.0f'%(x+0.017*math.cos(yb),y+0.017*math.sin(yb),math.degrees(math.atan2(math.sin(yb),math.cos(yb))),s*100))
