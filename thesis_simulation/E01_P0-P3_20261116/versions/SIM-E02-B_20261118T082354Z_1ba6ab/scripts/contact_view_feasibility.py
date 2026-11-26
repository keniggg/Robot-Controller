"""Screen a joint observation/contact movement without modifying the fixed camera."""
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import mujoco as mj
import sys
prior=Path(sys.argv[1]); carton=prior.parent/"CARTON-01_20261118T012933Z_fba230"
config=prior/"models/SIM_E01/carton_nominal"
mdl=mj.MjModel.from_xml_path(str(config/"model.xml"))
d=mj.MjData(mdl)
with np.load(config/"static_initial.npz",allow_pickle=False) as z:
    q0=np.copy(z["qpos"])
with np.load(config/"frozen_controls.npz",allow_pickle=False) as z:
    phases=z["segments"]; commands=np.copy(z["ctrl"])
qend=commands[np.where(phases=="pregrasp_dwell")[0][-1],:6]
model=mdl.body("diagnostic_target")
a=np.load(carton/'models/carton/surface_evidence.npz')['vertices_base_m']
long=a[[1,2]].mean(axis=0)-a[[0,3]].mean(axis=0)
A_yaw=np.arctan2(long[1],long[0])
e_yaw=Rotation.from_quat(np.roll(model.quat, -1)).as_euler("xyz")[2]
meta=json.loads((carton/"project/carton_static_render_v3/source_inputs/metadata_A.json").read_text())
A_arm=np.array(meta["joint_feedback"]["values"]["position"][:6])
A_obj=np.r_[a.mean(axis=0)[:2],.00625]
A_quat = np.array([np.cos(A_yaw/2),0,0,np.sin(A_yaw/2)])
A_transform=Rotation.from_euler("z",A_yaw-e_yaw).as_dcm()
lo,hi=mdl.jnt_range[:6].T.copy()
tcp=np.array([-.0002,-.0003,.13118])
def fk(q, a_case=True):
    d.qpos[:]=q0
    d.qpos[:6]=q
    if a_case:
        d.qpos[8:11]=A_obj
        d.qpos[11:15]=A_quat
    mj.mj_forward(mdl,d)
    wrist=d.body("Link6")
    rot=wrist.xmat.reshape(3,3).copy()
    return wrist.xpos.copy()+rot@tcp,rot
def score(q, C,R):
    op,ro=fk(q)
    return np.r_[12*(op-C), Rotation.from_dcm(R.T@ro).as_rotvec()]
def contact(q):
    origin,_=fk(q)
    joint_limit=np.max(np.maximum(q-hi,lo-q))
    contacts=[]
    for c in d.contact:
        a,b=map(int,(c.geom1,c.geom2))
        geoms=[mdl.geom(i).name for i in (a,b)]
        body_names=[mdl.body(mdl.geom_bodyid[i]).name for i in (a,b)]
        if c.dist<0 and set(geoms)!={"target_obb","detected_support_plane"}:
            contacts.append((geoms,body_names,c.dist))
    return {"violations":contacts, "limit":float(joint_limit)}
def sample_segment(a,b):
    return all(not contact((1-t)*a+t*b)["violations"] for t in np.linspace(0,1,70))
position0, R0=fk(qend,False)
position=A_obj + A_transform @(position0-q0[8:11])
orientation=A_transform @ R0
print("A target pose",A_obj.tolist(),A_quat.tolist(),"target TCP", position.tolist(),
      "E01 equivalent",position0.tolist(),qend.tolist())
rng=np.random.default_rng(45)
shiftq=qend.copy(); shiftq[0]=A_arm[0]
seeds=[A_arm,shiftq]+[rng.uniform(lo,hi) for _ in range(40)]
def ik(C,R, seeds):
    solutions=[]
    for s in seeds:
        result=least_squares(score,s,args=(C,R),bounds=(lo,hi),max_nfev=65)
        cost=float(np.linalg.norm(result.fun))
        if not solutions or not any(np.linalg.norm(q-result.x)<1e-3 for _,q,_ in solutions):
            solutions.append((cost,result.x,contact(result.x)))
    return sorted(solutions,key=lambda t:t[0])
solutions=ik(position,orientation,seeds)
for cost,q,evidence in solutions[:4]:
    print("pregrasp",cost,"q",q.tolist(),"checks",evidence,"direct clear",sample_segment(A_arm,q),
          "actual center & orientation residual",np.asarray(score(q,position,orientation)).tolist())
    if cost>.05 or evidence["violations"]:
        continue
    for dz in [.025,.040,.060]:
        C=position+[0,0,dz]
        c2,q2,e2=ik(C,orientation,[q,A_arm,shiftq])[0]
        seg0=sample_segment(A_arm,q2)
        seg1=sample_segment(q2,q)
        print("z_high",dz,c2,"q2",q2.tolist(),"checks",e2,"initial/intermediate clear",seg0,seg1)
        if c2<1e-4 and seg0 and seg1:
            break
