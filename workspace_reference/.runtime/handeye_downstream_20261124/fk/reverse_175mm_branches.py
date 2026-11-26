"""Bounded local inversion from exactly the three synthetic endpoints, without ROS."""
import hashlib
import json
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from verify_175mm_straight_paths import HERE, load_kwargs, first, visibility, describe, _box_corners, _stage_boxes

kw=load_kwargs()
src,fk=kw['source'],kw['fk']
wfile=HERE/'shift_with_support.json'
row=next(row for row in json.loads(wfile.read_text()) if row['shift_mm']==175)
shift=np.array(row['translation_xyz_m'])
mount=src['tool_from_camera']
target=fk(kw['current_joint_positions'])@mount
target[:3,3]+=shift
q_old=np.array(row['hypothetical_initial_joint_angles_rad'])
def error(q):
    pt=fk(q)@mount
    return np.r_[pt[:3,3]-target[:3,3],Rotation.from_dcm(pt[:3,:3].T@target[:3,:3]).as_rotvec()]
reports=[]
good=[]
for w in row['direction_results']:
    goal=np.array(w['q'])
    r=least_squares(error,goal,bounds=fk.limits.T,max_nfev=200,gtol=1e-13,ftol=1e-13,xtol=1e-13)
    v=error(r.x); dist=np.linalg.norm(v[:3]); ang=np.linalg.norm(v[3:])
    exact=dist<1e-7 and ang<1e-7
    reports.append(dict(seed_at_gap=w['gap'],position_error_m=dist,orientation_error_rad=ang,exact=bool(exact),
                        q=r.x.tolist(),evaluations=r.nfev,solver_status=r.status))
    if exact:
        good.append(r.x)
pairs=[]
for w in row['direction_results']:
    qgoal=np.array(w['q'])
    for q in good:
        d=float(np.max(np.abs(qgoal-q)))
        if d+1.e-6<np.max(np.abs(qgoal-q_old)):
            pairs.append((d,w['gap'],q,qgoal))
check=None
if pairs:
    delta,gap,qstart,qend=min(pairs,key=lambda r:r[0])
    samples=np.linspace(0.,1.,1001)
    tools=np.asarray([fk(q) for q in qstart+samples[:,None]*(qend-qstart)])
    cams=tools@mount
    args=(cams,src['camera'],src['view_limits']['effective_visibility_limits'],samples)
    obb,ov=visibility(src['corners_base']+shift,*args)
    prism,pv=visibility(src['arrival_projection']['prism_base']+shift,*args)
    arm=np.concatenate([_box_corners(c,np.eye(3),s) for _,c,s in _stage_boxes(np.eye(4),kw['gripper'],kw['opening_width_m'],'y','z')])
    plane=src['geometry']
    clearance=((arm@tools[:,:3,:3].swapaxes(1,2)+tools[:,None,:3,3])@np.array(plane['support_normal_base'])+plane['support_offset_m']).min(1)
    ok=clearance>=kw['gripper'].support_clearance_m-1e-9
    check=dict(gap=gap,q_start=qstart.tolist(),q_end=qend.tolist(),largest_delta_rad=delta,obb=obb,prism=prism,
               min_nominal_cad_clearance_m=describe(samples,clearance),passed_samples=int((ov&pv&ok).sum()))
result=dict(witness_sha256=hashlib.sha256(wfile.read_bytes()).hexdigest(),seed_results=reports,
            exact_tolerances_m_and_rad=1e-7,closer_pairs=len(pairs),closest_path=check,
            limitation='Only three bounded local inverse solves on a synthetic translation. No global reachability claim, device or MoveIt call.')
(HERE/'reverse_175mm_branches.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result))
