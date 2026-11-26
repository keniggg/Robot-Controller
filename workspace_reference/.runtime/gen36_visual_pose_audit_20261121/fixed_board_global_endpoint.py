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
rng=np.random.RandomState(20261121);out=[];prior=np.empty((0,6))
for frac in [.8,.9,1.0]:
    ref=start+frac*(goal-start)
    qs=np.tile(ref,(45000,1)); bounds=np.column_stack((limits[changed,0]+.5,limits[changed,1]-.5))
    qs[:,changed]=rng.uniform(bounds[:,0],bounds[:,1],size=(len(qs),4))
    qs=np.vstack([qs,np.tile(ref,(len(prior),1)),ref]);qs[-len(prior)-1:-1,changed]=prior[:,changed]
    minmargin=np.concatenate([metric_gaps(rr).min(1) for rr in np.array_split(qs,23)])
    seeds=[]
    for i in np.argsort(-minmargin):
        if all(np.linalg.norm(qs[i,changed]-prev[changed])>18 for prev in seeds):seeds.append(qs[i])
        if len(seeds)>=12:break
    fits=[]
    for seed in seeds:
        def constrained(x):
            q=ref.copy();q[changed]=x[:4];return metric_gaps(q[None,:])[0]-x[4]
        def loss(x):
            return -x[4]+.10*np.linalg.norm((x[:4]-ref[changed])/15)
        sx=np.r_[seed[changed],metric_gaps(seed[None,:])[0].min()]
        res=minimize(loss,sx,method='SLSQP',bounds=[tuple(x) for x in bounds]+[(-300.,150.)],constraints=[dict(type='ineq',fun=constrained)],options=dict(maxiter=100,ftol=.002))
        q=ref.copy();q[changed]=res.x[:4];mm=metric_gaps(q[None,:])[0].min();fits.append((mm,q))
    fits.sort(key=lambda pair:-pair[0]);prior=np.asarray([q for _,q in fits]);seen=[]
    for mm,q in fits:
        if any(np.linalg.norm(q-v)<5. for v in seen):continue
        seen.append(q)
        dg=details(q);row=dict(fraction=frac,q_deg=q.tolist(),delta_failure_deg=(q-goal).tolist(),margin_scale=float(mm),metrics=dg)
        out.append(row);print(frac,round(mm,2),q.round(1),[(round(s['minimum_edge_px']),round(s['minimum_depth_mm']),round(s['minimum_plane_clearance_mm'])) for s in dg.values()],flush=True)
with Path(sys.argv[1]).open('x') as f:json.dump(dict(source=str(geo_path),source_hash=sha(geo_path),results=out,definition='Geometric score = minimum over both models of (edge -49px)/1.5, (depth-120mm), (clearance-40mm). With fixed J2 & J3. 45000 fixed-seed uniform guesses, SLSQP maximization near 12 distributed seeds. Offline model hypotheses, no reachability or continuous-path guarantee.'),f,indent=2)
