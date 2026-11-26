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
def batch_fk(fk,q):
    mats=np.tile(np.eye(4),(len(q),1,1))
    for base,idx,axis in fk.chain:
        mats=mats@base
        if idx is None:continue
        x,y,z=axis;K=np.array([[0.,-z,y],[z,0,-x],[-y,x,0]]); a=np.deg2rad(q[:,idx])[:,None,None]
        R=np.eye(3)+np.sin(a)*K+(1-np.cos(a))*(K@K)
        mats[:,:3,:3]=mats[:,:3,:3]@R
    return mats
def metric_gaps(q):
    margins=[]
    for fk,cam,board,n,points in models.values():
        t=batch_fk(fk,q);c=t@cam
        pp=(points[None,:,:]-c[:,None,:3,3])@c[:,:3,:3]; d=pp[:,:,2]
        z=np.maximum(.001,d);u=intr['cx']+intr['fx']*pp[:,:,0]/z;v=intr['cy']+intr['fy']*pp[:,:,1]/z
        pc=local[None,:,:]@t[:,:3,:3].transpose(0,2,1)+t[:,None,:3,3]
        clearance=((pc-board[:3,3])@n).min(1)
        margins.extend([(u.min(1)-49)/1.5,(W-1-u.max(1)-49)/1.5,(v.min(1)-49)/1.5,(H-1-v.max(1)-49)/1.5,
                        (d.min(1)-.12)*1000,(clearance-.04)*1000])
    return np.array(margins).T
from scipy.optimize import minimize
from scipy.spatial import cKDTree
out=[];active=[3,4,5]
# Along smooth monotone base rotation, retain both failed elbow coordinates as prescribed.
# Score all single-axis +/-4.8 degree extreme poses as a screen; original proof is separate.
variation=np.vstack([np.zeros((1,6)),np.eye(6)*4.8,-np.eye(6)*4.8]);last=start.copy()
for frac in np.arange(0,1.001,.025):
    ref=start+frac*(goal-start);ref[0]=start[0]+frac*(-66.-start[0])
    q=ref.copy()
    def loss(x):
        q[active]=x;cur=metric_gaps(q[None,:]); box=metric_gaps(q[None,:]+variation).min(axis=0)
        # metric_gaps units: first four rows per model are (edge_px-49)/1.5, others mm excess.
        R=np.r_[np.minimum(0,cur-np.tile([28,28,28,28,37,31],2)).ravel()/3.,np.minimum(0,box-np.tile([-9,-9,-9,-9,9,10],2)).ravel()/3.]
        return np.r_[R,(x-last[active])/12,(x[2]-frac*63)/1.5,(x-np.array([54.,-82.,62.]))/190]
    if frac==0:q=start.copy()
    else:
        opts=[]
        for guess in [last[active],np.array([25.,-75.,25.]),np.array([60.,-82.,65.])]:
            res=least_squares(loss,np.clip(guess,limits[active,0]+4.9,limits[active,1]-4.9),bounds=(limits[active,0]+4.9,limits[active,1]-4.9),max_nfev=85,ftol=8e-5)
            opts.append(res)
        q[active]=min(opts,key=lambda r:r.cost).x
    d=details(q);edge=metric_gaps((q+variation)).min(axis=0);jump=np.max(abs(q-last));last=q.copy()
    print(round(frac,3),q.round(1),round(jump,1),[(round(s['minimum_edge_px']),round(s['minimum_depth_mm']),round(s['minimum_plane_clearance_mm'])) for s in d.values()],flush=True)
    out.append(dict(fraction=float(frac),q_deg=q.tolist(),delta_from_failure_deg=(q-goal).tolist(),metrics=d,max_axis_step_vs_previous_deg=jump,point_sample_support=edge.tolist()))
with Path(sys.argv[1]).open('x') as f:json.dump(dict(rows=out,scope='Monotone J1/J2/J3 trial retaining fixed board at S27; point sample score uses +/-4.8deg per-axis but is not continuous proof; explicit board-box proof is separate.'),f,indent=2)
