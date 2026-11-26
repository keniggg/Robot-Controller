"""Track stationary appearance through the recorded motion using RGB only."""
from pathlib import Path
import json
import socket
import cv2
import numpy as np
import rosbag
from cv_bridge import CvBridge
def offline(*a,**k): raise RuntimeError('archive only')
socket.socket.connect=socket.socket.connect_ex=offline
cv2.setNumThreads(1)
here=Path(__file__).resolve().parent
st=json.loads((here/'frames.json').read_text());start=st[0]['stamp_ns'];end=st[3]['stamp_ns']
bagfile=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162/keyframes.bag')
def crop_mask(im, p):return cv2.fillPoly(np.zeros(im.shape[:2],np.uint8),[np.array(p,np.int32)],255)
def grey(im): return cv2.createCLAHE(3.,(8,8)).apply(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY))
ims=[];current=0
with rosbag.Bag(str(bagfile)) as bag:
 bridge=CvBridge()
 for _,m,_ in bag.read_messages(topics=['/supervisor/camera/color/image_raw']):
  t=m.header.stamp.to_nsec()
  if t<start or t>end or start<t<1795504162000000000 or (t<end and t-current<.11e9):continue
  current=t;ims.append((t,grey(bridge.imgmsg_to_cv2(m,'bgr8'))))
assert ims[0][0]==start and ims[-1][0]==end
a=ims[0][1];tab=crop_mask(a,[[8,153],[398,58],[501,207],[631,442],[627,473],[12,474]])
targ=crop_mask(a,[[222,230],[352,243],[350,280],[213,261]])
tab &= 255-cv2.dilate(targ,np.ones((48,48),np.uint8))
b=ims[-1][1];endtab=crop_mask(b,[[9,16],[638,16],[638,473],[190,473],[8,335]])
endtab &= 255-cv2.dilate(crop_mask(b,[[269,303],[455,249],[480,315],[292,360]]),np.ones((48,48),np.uint8))
features=cv2.goodFeaturesToTrack(a,maxCorners=2500,qualityLevel=.001,minDistance=6,mask=tab,blockSize=5)
p1,p2=features.copy(),features.copy();old=a; counts=[];err_accum=np.zeros(len(features))
opt=dict(winSize=(21,21),maxLevel=3,criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,24,.01))
for idx,(t,im) in enumerate(ims[1:],1):
 f,ok,err=cv2.calcOpticalFlowPyrLK(old,im,p2,None,**opt);r,ok2,e2=cv2.calcOpticalFlowPyrLK(im,old,f,None,**opt)
 distance=np.linalg.norm((r-p2)[:,0],axis=1); keep=(ok[:,0]>0)&(ok2[:,0]>0)&(distance<1.)&(err[:,0]<30)&(f[:,0,0]>=6)&(f[:,0,0]<647)&(f[:,0,1]>=6)&(f[:,0,1]<483)
 p1,p2=p1[keep],f[keep];err_accum=(err_accum+distance)[keep];old=im;counts.append(len(p1))
ix=np.flatnonzero(endtab[np.rint(p2[:,0,1]).astype(int),np.rint(p2[:,0,0]).astype(int)]!=0)
p1,p2=p1[ix,0],p2[ix,0];print(len(ims),'initial corners',len(features),'endtracks',len(p1))
np.savez_compressed(here/'tracks.npz',a=p1,b=p2,fb_sum=err_accum[ix],counts=counts,stamps=[x[0] for x in ims])
