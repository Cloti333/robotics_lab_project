import sys, math, cv2, numpy as np
sys.path.insert(0,'/home/user/ros2_ws/src/kuka_vision')
from kuka_vision.camera_model import CameraModel
pre=sys.argv[1]; truth=np.array([float(x) for x in sys.argv[2].split(',')])
rgb=np.load(pre+'_rgb.npy'); d=np.load(pre+'_depth.npy'); H,W=d.shape
cam=CameraModel(3.5,0,1.5,0.4,math.pi,1.2)
hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
mask=cv2.inRange(hsv,np.array([0,0,18]),np.array([180,95,int(sys.argv[3]) if len(sys.argv)>3 else 190]))
k=np.ones((3,3),np.uint8); mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,k); mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,k)
v,u=np.nonzero(mask); dd=d[v,u]; f=np.isfinite(dd)&(dd>0.1)&(dd<8); u,v,dd=u[f],v[f],dd[f]
P=cam.pixels_to_world(u,v,dd,W,H); r=np.hypot(P[:,0],P[:,1])
keep=(P[:,2]>0.003)&(P[:,2]<2.5)&(np.abs(P[:,0])<2.5)&(np.abs(P[:,1])<2.5)&(r>0.25)
vm=np.zeros((H,W),np.uint8); vm[v[keep],u[keep]]=1
world=np.full((H,W,3),np.nan); world[v[keep],u[keep]]=P[keep]
cnt,lab,st,_=cv2.connectedComponentsWithStats(vm,connectivity=8)
ov=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR).copy()
rows=[]
for L in range(1,cnt):
  if st[L,4]<8: continue
  c=world[lab==L]; rad=np.hypot(c[:,0],c[:,1]); hv=hsv[lab==L]
  rows.append((np.percentile(rad,90),L,st[L,4],c.mean(0),np.percentile(c[:,2],[5,95]),np.median(hv[:,2]),np.median(hv[:,1])))
rows.sort(reverse=True,key=lambda x:x[0])
for s,L,a,m,zr,vv,ss in rows[:8]:
  print(f'L{L} score {s:.3f} area {a} mean {np.round(m,3)} z5-95 {np.round(zr,3)} medV {vv} medS {ss}')
best=rows[0][1]; ov[lab==best]=(255,0,255)
c0=np.median(world[lab==best],axis=0)
comps=[world[lab==L] for L in range(1,cnt)]
C=np.concatenate([c for c in comps if np.linalg.norm(np.median(c,axis=0)-c0)<0.12])
lo=np.percentile(C[:,2],5); tips=C[C[:,2]<=lo+0.03]
print('merged n',len(C),'lowest',round(lo,3),'est',np.round([np.median(tips[:,0]),np.median(tips[:,1]),lo+0.015],4),'truth',truth, 'zrange', np.round(np.percentile(C[:,2],[0,5,50,95]),3))
for s,L,*_ in rows[1:6]: ov[lab==L]=(0,255,0)
px=cam.world_to_pixel(truth,W,H); cv2.circle(ov,(int(px[0]),int(px[1])),6,(255,255,0),2)
cv2.imwrite(pre+'_overlay.png',ov); print('truth px',px)
for q in (2,5):
  mid=[(np.percentile(tips[:,i],q)+np.percentile(tips[:,i],100-q))/2 for i in (0,1)]
  print(f'midpoint q{q}: xy {np.round(mid,4)} err_mm {np.round((np.array(mid)-truth[:2])*1000,1)}  z(-0.035) {lo-0.035:.4f}')
