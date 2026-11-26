from pathlib import Path
import json,sys,os,math
import numpy as np
from itertools import product
sys.path.insert(0,'/tmp/anchor01/native')
from pilot01_readonly import BASE,REUSE,Preview
from prepare_anchor_candidate import front_fov
os.environ['MUJOCO_GL']='disable'
sys.path.insert(0,str(REUSE/'.runtime/mujoco-3.2.3'))

# This finite, stereo-free design grid uses a detached, no-step state.
# Each signed Joint1 direction has one trajectory family; Joint6 explores a stationary fallback only.
GRID={'Joint1':[round(i*.04,2) for i in range(-16,17)],'Joint5':[round(i*.04,2) for i in range(-14,15)],'Joint6':[round(i*.08,2) for i in range(-13,14)]}
def run(root):
 source=json.loads((root/'evidence/observed_start.json').read_bytes())
 camera=Preview(root/'models/frozen_scene/model.xml',source)
 result=[]
 for name, offsets in GRID.items():
  i=int(name[-1])-1
  for offset in offsets:
   q=source['qpos'][:6].copy()
   q[i]+=offset
   p,r=camera.pose(q)
   optical=np.eye(4); optical[:3,3]=p;optical[:3,:3]=r@np.diag([1.,-1.,-1.])
   lo,hi=float(camera.model.jnt_range[i,0]),float(camera.model.jnt_range[i,1])
   fov=front_fov(np,camera,optical)
   row=dict(joint=name,offset=offset,limit_ok=lo<=q[i]<=hi,q=q,
            dx_mm=1000*float(np.linalg.norm(camera.start_pos-p)),
            radial_towards_mm=1000*float(np.linalg.norm(camera.target_center-camera.start_pos)-np.linalg.norm(camera.target_center-p)),
            **fov)
   result.append(row)
 return result
if __name__=='__main__':
 root=Path(sys.argv[1])
 with Path(sys.argv[2]).open('x') as f:
  json.dump(run(root),f)
