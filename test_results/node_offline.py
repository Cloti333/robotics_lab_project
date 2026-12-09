"""Replays detect_gripper's image_callback logic on a saved frame."""
import sys, math, cv2, numpy as np
sys.path.insert(0,'/home/user/ros2_ws/src/kuka_vision')
from kuka_vision.camera_model import CameraModel
pre=sys.argv[1]; MIN=int(sys.argv[2]); MERGE=float(sys.argv[3])
rgb=np.load(pre+'_rgb.npy'); depth=np.load(pre+'_depth.npy'); H,W=depth.shape
cam=CameraModel(3.5,0,1.5,0.4,math.pi,1.2)
hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV); mask=cv2.inRange(hsv,np.array([0,0,18]),np.array([180,95,60]))
k=np.ones((3,3),np.uint8); mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,k); mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,k)
J=float(sys.argv[4]) if len(sys.argv)>4 else 0
if J>0:
  dz=np.nan_to_num(depth.astype(np.float32),nan=0.0,posinf=0.0,neginf=0.0)
  jump=cv2.dilate(dz,k)-cv2.erode(dz,k); mask[jump>J]=0
v,u=np.nonzero(mask); d=depth[v,u]; f=np.isfinite(d)&(d>0.1)&(d<8); u,v,d=u[f],v[f],d[f]
P=cam.pixels_to_world(u,v,d,W,H); r=np.hypot(P[:,0],P[:,1])
keep=(P[:,2]>0.003)&(P[:,2]<2.5)&(np.abs(P[:,0])<2.5)&(np.abs(P[:,1])<2.5)&(r>0.25)
vm=np.zeros((H,W),np.uint8); vm[v[keep],u[keep]]=1
world=np.full((H,W,3),np.nan); world[v[keep],u[keep]]=P[keep]
cnt,lab,st,_=cv2.connectedComponentsWithStats(vm,connectivity=8)
best=None; comps=[]
for L in range(1,cnt):
  c=world[lab==L]; comps.append(c)
  if st[L,4]<MIN: continue
  s=np.percentile(np.hypot(c[:,0],c[:,1]),90)
  if best is None or s>best[0]: best=(s,c,L)
print('best',best[2],'score',round(best[0],3),'area',len(best[1]),'median',np.round(np.median(best[1],0),3))
for c in comps:
  m=np.median(c,0)
  if np.linalg.norm(m-np.median(best[1],0))<MERGE: print(' merged n',len(c),'median',np.round(m,3),'zmin',round(c[:,2].min(),3))
center=np.median(best[1],0)
C=np.concatenate([c for c in comps if np.linalg.norm(np.median(c,0)-center)<MERGE] or [best[1]])
R=float(sys.argv[5]) if len(sys.argv)>5 else 0
if R>0:
  C=C[np.linalg.norm(C-np.median(C,0),axis=1)<R]
lo=np.percentile(C[:,2],5); tips=C[C[:,2]<=lo+0.03]
mid=0.5*(np.percentile(tips[:,:2],2,0)+np.percentile(tips[:,:2],98,0))
print('pos',np.round([mid[0],mid[1],lo-0.035],4))
print('tips n',len(tips),'y pct',np.round(np.percentile(tips[:,1],[0,2,10,50,90,98,100]),3),'x pct',np.round(np.percentile(tips[:,0],[2,50,98]),3))
for c in comps:
  m=np.median(c,0)
  if np.linalg.norm(m-center)<MERGE: print('  comp n',len(c),'y',np.round([c[:,1].min(),c[:,1].max()],3),'z',np.round([c[:,2].min(),c[:,2].max()],3))
