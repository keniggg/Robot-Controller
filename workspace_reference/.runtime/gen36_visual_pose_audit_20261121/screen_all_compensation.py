"""Predict nominal board visibility and gripper clearance. No services or motion."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

anchor,urdf_file,output=map(Path,sys.argv[1:])
sys.path.insert(0,str(Path.cwd()/'.runtime'))
from audit_joint_metric_identifiability import MetricFk
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.grasp.gripper_geometry import _box_corners,_stage_boxes
record=json.loads(anchor.read_bytes())
fk=MetricFk(urdf_file.read_text())
q0=np.array(record['accepted_positions_rad'])
Y=np.array(record['T_base_board']);X=np.array(record['T_tool_camera'])
k=record['camera_parameters']['runtime_profile']['geometry_intrinsics']
board=(Y@np.array([[u,v,0,1] for u in (0,.18) for v in (0,.135)]).T).T
n=Y[:3,2]*np.sign(Y[2,2])
grip=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
local=np.concatenate([_box_corners(c,np.eye(3),size) for _,c,size in _stage_boxes(np.eye(4),grip,q0[6],'y','z')])
def geom(q):
    tool=fk(q);C=tool@X
    relative=(np.linalg.inv(C)@board.T).T[:,:3]
    depth=relative[:,0]
    d=np.maximum(depth,.025)
    u=k['cx']-k['fx']*relative[:,1]/d
    v=k['cy']-k['fy']*relative[:,2]/d
    gaps=np.array([u.min(),k['width']-1-u.max(),v.min(),k['height']-1-v.max()])
    clearance=min((local@tool[:3,:3].T+tool[:3,3]-Y[:3,3])@n)
    return gaps,depth,clearance
def score(q):
    gap,dep,cl=geom(q)
    return dict(edge_px=float(gap.min()),depth_mm=float(1000*dep.min()),clearance_mm=float(1000*cl),q_deg=np.rad2deg(q[:6]).tolist())
scan=[]
for j3 in range(0,71,5):
    q=q0.copy()
    q[2]=np.deg2rad(j3)
    scan.append(dict(j3_deg=j3,**score(q)))
# Allow compensating shoulder/wrist angles to screen candidate observations.
# Bounds are taken from the deployed URDF, with no implied path approval.
import xml.etree.ElementTree as ET
tree=ET.fromstring(urdf_file.read_text())
edited=[0,1,3,4,5]
bounds=[tuple(float(tree.find("joint[@name='Joint%d']/limit"%(i+1)).get(key)) for key in ('lower','upper')) for i in edited]
lo,hi=np.array(bounds).T
last=q0[edited].copy()
candidates=[]
for j3 in range(0,71,5):
    q=q0.copy()
    q[2]=np.deg2rad(j3)
    def residual(x):
        q[edited]=x
        gap,dep,cl=geom(q)
        return np.r_[np.maximum(0.,50.-gap)/10.,np.maximum(0.,.15-dep)*100.,
                     max(0.,.065-cl)*100.,.25*(x-q0[edited])]
    x=least_squares(residual,np.clip(last,lo+1e-9,hi-1e-9),bounds=(lo,hi),max_nfev=100).x
    q[edited]=x;last=x
    candidates.append(dict(j3_deg=j3,**score(q)))
with output.open('x') as f:json.dump(dict(scope='Model-only endpoint screen; no path, collision or live permission.',single_axis=scan,compensated_endpoint=candidates),f,indent=2,allow_nan=False)
for case,rows in [('single',scan),('compensated',candidates)]:
 print(case,[(r['j3_deg'],round(r['edge_px']),round(r['clearance_mm'])) for r in rows[::2]])
