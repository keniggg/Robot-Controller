"""Manually identifiable vertices of the printed, double-ended logo border, no depth."""
import cv2
import json
from pathlib import Path
import numpy as np
h=Path(__file__).resolve().parent
pair=json.loads((h/'four_controls.json').read_text())
frames=json.loads((h/'frames.json').read_text())
a=np.array([[254.75,249.75],[266.25,240.5],[261.75,260.5],[327.25,246.],[337.,257.],[324.,267.75]])
b=np.array([[326.5,326.5],[334.,305.25],[349.25,339.25],[422.,279.75],[446.75,293.25],[436.5,315.25]])
labels=['left tip','left upper shoulder','left lower shoulder','right upper shoulder','right tip','right lower shoulder']
def signed(F,a,b):
 line=np.c_[a,np.ones(len(a))]@F.T
 return (np.c_[b,np.ones(len(b))]*line).sum(1)/np.linalg.norm(line[:,:2],axis=1)
def matrix(T,K):
 t=T[:3,3];S=np.array([[0,-t[2],t[1]],[t[2],0,-t[0]],[-t[1],t[0],0]])
 return np.linalg.inv(K).T@S@T[:3,:3]@np.linalg.inv(K)
def distance_lower_bound(F, source, dest, radius):
 """Every pair of points in both coordinate boxes has at least this residual."""
 offsets = np.array([[-radius,-radius],[-radius,radius],[radius,-radius],[radius,radius]])
 x = np.column_stack((source+offsets,np.ones(4)))
 y = np.column_stack((dest+offsets,np.ones(4)))
 lines = x@F.T
 # Bilinear numerator has its extrema at corners of the product box.
 dots = y@lines.T
 numerator = max(0.0, float(dots.min()), float(-dots.max()))
 # The maximum of the convex line normal length is achieved at a corner.
 return numerator/np.linalg.norm(lines[:,:2],axis=1).max()
f=frames[0];K=np.array([[f['fx'],0,f['cx']],[0,f['fy'],f['cy']],[0,0,1.]])
variants={}
for v in pair['summary']:
 A=np.array(pair['matrices']['0'][v]);B=np.array(pair['matrices']['3'][v]);F=matrix(np.linalg.inv(B)@A,K)
 vals=signed(F,a,b)
 reverse = signed(F.T,b,a)
 variants[v]=dict(signed_px=vals.tolist(),median_abs_px=float(np.median(np.abs(vals))),reverse_abs_median_px=float(np.median(np.abs(reverse))))
 variants[v]['lower_bounds_with_both_images_plusminus_2px_per_axis'] = [
     float(distance_lower_bound(F,x,y,2.0)) for x,y in zip(a,b)
 ]
r=dict(stamps=[frames[i]['stamp_ns'] for i in (0,3)],labels=labels,a=a.tolist(),b=b.tolist(),error=variants)
(h/'manual_logo.json').write_text(json.dumps(r,indent=2)+'\n')
print({k:np.round(v['signed_px'],2).tolist() for k,v in variants.items()})
tiles=[]
for i,coords,rect in [(0,a,(190,215,369,301)),(3,b,(258,225,492,367))]:
 x,y,x1,y1=rect; im=cv2.imread(str(h/f'{i}_color.png')); image=cv2.resize(im[y:y1,x:x1],None,fx=3,fy=3,interpolation=cv2.INTER_NEAREST)
 for n,q in enumerate((coords-[x,y])*3):
  u,v=map(int,np.rint(q));cv2.circle(image,(u,v),5,(0,180,255),1,cv2.LINE_AA);cv2.putText(image,str(n+1),(u-2,v-8),0,.42,(0,255,255),1,cv2.LINE_AA)
 tiles.append(image)
maxw=max(t.shape[1] for t in tiles)
cv2.imwrite(str(h/'named_logo_features.png'),np.vstack([cv2.copyMakeBorder(t,0,0,0,maxw-t.shape[1],cv2.BORDER_CONSTANT) for t in tiles]))
