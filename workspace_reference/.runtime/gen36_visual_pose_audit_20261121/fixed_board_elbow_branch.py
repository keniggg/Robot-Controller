"""Offline endpoint screening. Never connects to a robot."""
import json,sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from plan_board_placement_tolerance import MAINT,MODELS,metric,OPT,sha
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry,_stage_boxes,_box_corners
from alicia_flexible_grasp.vision.rgbd_rectification import rectification_rgb_valid_mask

station=MAINT/'gen36_board_a03_s27_j3'; geo_path=next(station.glob('*post_hold_geometry.json')); g=json.loads(geo_path.read_bytes())
w_path=MAINT/'gen36_coordinate_chain_audit_20261121_a01/current_witnesses.json'; w=json.loads(w_path.read_bytes())
start=np.rad2deg(g['accepted_positions_rad'][:6]); goal=np.rad2deg(w['actual_stationary']['accepted_positions_rad'][:6]); opening=g['accepted_positions_rad'][6]
grip=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
local=np.concatenate([_box_corners(c,np.eye(3),size) for _,c,size in _stage_boxes(np.eye(4),grip,opening,'y','z')])
intr=g['camera_parameters']['runtime_profile']['geometry_intrinsics']
W,H=intr['width'],intr['height']; mask=rectification_rgb_valid_mask(g['camera_parameters'],(H,W))
cs=np.array([[x,y,0.,1.] for x,y in [(0,0),(.18,0),(.18,.135),(0,.135)]])
models={}
for k,(u,uh,h,hh) in MODELS.items():
    assert sha(u)==uh and sha(h)==hh
    fk=metric.MetricFk(u.read_text()); hand=metric.handeye(h)[0]; board=fk(np.deg2rad(start))@hand@np.array(g['T_camera_board']); normal=board[:3,2]*np.sign(board[2,2])
    models[k]=(fk,hand@OPT,board,normal,(cs@board.T)[:,:3]); print(k)
root=ET.fromstring(MODELS['deployed'][0].read_text());limits=np.rad2deg(np.array([[float(root.find("joint[@name='Joint%d']/limit"%i).get(x)) for x in ('lower','upper')] for i in range(1,7)]))
changed=[0,3,4,5]
def geometry(q,k):
    fk,cam,board,n,points=models[k];t=fk(np.deg2rad(q)); c=t@cam
    p=(points-c[:3,3])@c[:3,:3]; d=p[:,2]; div=np.maximum(.025,d)
    u=intr['cx']+intr['fx']*p[:,0]/div; v=intr['cy']+intr['fy']*p[:,1]/div
    edge=np.array([min(u),W-1-max(u),min(v),H-1-max(v)])
    cl=min((local@t[:3,:3].T+t[:3,3]-board[:3,3])@n)
    mid=(points.mean(0)-c[:3,3])@c[:3,:3]; cent=np.array([intr['cx']+intr['fx']*mid[0]/mid[2],intr['cy']+intr['fy']*mid[1]/mid[2]])
    box0=np.floor([min(u)-45,min(v)-45]).astype(int);box1=np.ceil([max(u)+45,max(v)+45]).astype(int)
    supported=bool((box0>=0).all() and (box1<[W,H]).all() and mask[box0[1]:box1[1]+1,box0[0]:box1[0]+1].all())
    return edge,1000*d,1000*cl,cent,mid,abs(n@(c[:3,:3]@mid))/np.linalg.norm(mid),supported
def details(q):
    ans={}
    for k in models:
        edge,depth,cl,cent,mid,inc,supported=geometry(q,k)
        ans[k]=dict(minimum_edge_px=min(edge),minimum_depth_mm=min(depth),minimum_plane_clearance_mm=cl,center_uv=cent.tolist(),
            center_distance_mm=1000*np.linalg.norm(mid),incidence_from_plane_normal_deg=np.rad2deg(np.arccos(np.clip(inc,0,1))),rgb_supported_45px=supported)
    return ans
rows=[]
end=goal.copy();end[changed]=[-62.,53.,-83.5,52.]
for frac in np.arange(0,1.01,.05):
    target=start+frac*(end-start); q=target.copy()
    def residual(x):
        q[changed]=x; e=[]
        for k in models:
            ed,de,cl,cent,mid,inc,supported=geometry(q,k)
            e.extend(np.maximum(0,103-ed)/5);e.extend(np.maximum(0,157-de)/4);e.append(max(0,70-cl)/3)
            e.extend((cent-np.array([325,245]))/250);e.append(max(0,.65-inc)*15)
        e.extend((x-target[changed])/12)
        if frac>0:e.extend((x-last[changed])/18)
        return e
    if frac>0:
        opts=[]
        for x0 in [target[changed],last[changed]]:
            opt=least_squares(residual,x0,bounds=(limits[changed,0]+5,limits[changed,1]-5),max_nfev=65,ftol=2e-6)
            opts.append(opt)
        best=min(opts,key=lambda o:o.cost);q[changed]=best.x
    last=q.copy();dg=details(q)
    rows.append(dict(fraction=float(frac),q_deg=q.tolist(),delta_from_failure_deg=(q-goal).tolist(),metrics=dg))
    print(round(float(frac),2),q.round(1), [(round(v['minimum_edge_px']),round(v['minimum_plane_clearance_mm']),round(v['minimum_depth_mm'])) for v in dg.values()],flush=True)
out=dict(s27_source=str(geo_path),s27_hash=sha(geo_path),failure_source=str(w_path),failure_hash=sha(w_path),
    actual_failure_deg=goal.tolist(),actual_failure_fixed_board=details(goal),actual_s27_deg=start.tolist(),rows=rows,
    scope='Positions are offline planned anchors, with fixed-board nominal corner projections and CAD clearance. Intermediate source poses and actual motion are not asserted. No live path validity or contact checks.')
with Path(sys.argv[1]).open('x') as f: json.dump(out,f,indent=2,allow_nan=False)
