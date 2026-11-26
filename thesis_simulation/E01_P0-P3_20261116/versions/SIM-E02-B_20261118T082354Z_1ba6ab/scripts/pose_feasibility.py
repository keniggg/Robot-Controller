"""Optional geometric-only feasibility screen of an E01-table A-style wrist heading."""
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
model=mdl.body("diagnostic_target")
a=np.load(carton/'models/carton/surface_evidence.npz')['vertices_base_m']
long=a[[1,2]].mean(axis=0)-a[[0,3]].mean(axis=0)
A_yaw=np.arctan2(long[1],long[0])
e_yaw=Rotation.from_quat(np.roll(model.quat, -1)).as_euler("xyz")[2]
meta=json.loads((carton/"project/carton_static_render_v3/source_inputs/metadata_A.json").read_text())
At=np.array(meta["T_base_from_color_optical"]["rgb"]["T_base_from_optical"])
top_model=np.array([q0[8],q0[9],q0[10]+.00640])
rz=Rotation.from_euler("z",e_yaw-A_yaw).as_dcm()
center=rz@(At[:3,3]-a.mean(axis=0))+top_model
cam=rz@At[:3,:3]
target_t=At[:3,:3].T@(a.mean(axis=0)-At[:3,3])
target_long=At[:3,:3].T@long
qfirst=np.array(meta["joint_feedback"]["values"]["position"][:6])
diag=np.diag([1.,-1.,-1.])
lo,hi=mdl.jnt_range[:6].T.copy()
def fk(q):
    d.qpos[:]=q0
    d.qpos[:6]=q
    mj.mj_forward(mdl,d)
    dc=d.camera("unknown_rgbd")
    return dc.xpos.copy(),dc.xmat.reshape(3,3).copy()@diag
def score(q, C,R):
    op,ro=fk(q)
    return np.r_[4*(op-C), Rotation.from_dcm(R.T@ro).as_rotvec()]
def contact(q):
    origin,_=fk(q)
    joint_limit=np.max(np.maximum(q-hi,lo-q))
    contacts=[]
    for c in d.contact:
        a,b=map(int,(c.geom1,c.geom2))
        geoms=[mdl.geom(i).name for i in (a,b)]
        if c.dist<0 and set(geoms)!={"target_obb","detected_support_plane"}:
            contacts.append((geoms,c.dist))
    return {"violations":contacts, "limit":float(joint_limit)}
print("target",center.tolist(), "optical center",target_t.tolist(), "A yaw/dynamic yaw radians",A_yaw,e_yaw)
e_q=np.minimum(hi-1e-8,np.maximum(lo+1e-8,q0[:6]))
rng=np.random.default_rng(45)
seeds=[qfirst,e_q]+[rng.uniform(lo,hi) for _ in range(50)]
solutions=[]
for s in seeds:
    result=least_squares(score,s,args=(center,cam),bounds=(lo,hi),max_nfev=70)
    cost=float(np.linalg.norm(result.fun))
    if not solutions or not any(np.linalg.norm(q-result.x)<1e-3 for _,q,_ in solutions):
        solutions.append((cost,result.x,contact(result.x)))
for cost,q,evidence in sorted(solutions,key=lambda t:t[0])[:7]:
    print("fit",cost,"q",q.tolist(),"checks",evidence,"transition_guard",all(
        not contact((1-t)*q+ t*e_q)["violations"] for t in np.linspace(0,1,60)))
