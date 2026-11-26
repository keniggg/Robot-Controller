"""Data/kinematics bindings for the registered stable-target-only design."""
import csv,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
CFG=json.loads((ROOT/'configs/design_search.json').read_text())
PRIOR=ROOT.parent/CFG["prior"]
sys.path.insert(0,str(PRIOR/'source_snapshot'))
import geometric_pair as g
from reappear_geometry import outline,crop,area
def read(path):return json.loads(path.read_text())
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,data):
    with path.open("x",encoding="utf8") as f:json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False);f.write("\n")
def write_csv(path,rows,keys=None):
    with path.open("x",newline="",encoding="utf8") as f:
        w=csv.DictWriter(f,keys or list(rows[0]));w.writeheader();w.writerows(rows)
def settle():
    src=ROOT/"audit/init/independent_camera_settled/observed_start.json"
    st=read(src)
    prior=read(Path(CFG["settled_source"]))
    assert bytes(np.array(st["state"],dtype="<f8"))==bytes(np.array(prior["state"],dtype="<f8"))
    g.d.qpos[:]=st["qpos"];g.mj.mj_forward(g.m,g.d)
    g.tar=g.d.xpos[g.pr.body].copy()
    g.vertices=np.vstack((g.pr.box@g.d.geom_xmat[g.pr.geom].reshape(3,3).T+g.d.geom_xpos[g.pr.geom],
                          g.pr.skin@g.d.xmat[g.pr.body].reshape(3,3).T+g.tar))
    return st
st=settle()
sdir=ROOT/"raw/independent_settled"
qual=read(sdir/"settling_result.json")
trajectory=[json.loads(x) for x in (sdir/"trajectory.jsonl").read_text().splitlines()];s,e=[qual[k] for k in ("stable_window_step_start","stable_window_step_end")]
stable=[x for x in trajectory if s<=x["step"]<=e]
assert len(stable)==e-s+1 and all(x["stable_sample"] for x in stable)
local_body=g.vertices-g.tar  # only used by full 12-point kinematic projection path
hand=read(Path(g.PROTOCOL["sources"]["handeye"]));tt=np.array(hand['T_palm_tool'])
def physical(q):
    o=g.physical(np.asarray(q,float))
    if o is None:return None
    body=g.m.body('Link6').id;mat=np.eye(4);mat[:3,:3]=g.d.xmat[body].reshape(3,3);mat[:3,3]=g.d.xpos[body]
    o["T_world_tool0"]=(mat@tt).tolist();o["finger_q_m"]=g.d.qpos[6:8].tolist()
    o["unexpected_static_geom_contacts"]=[p for p in o["static_geom_contacts"] if set(p[:2])!={"target_obb","carton_work_support_geom"}]
    return o
def eval_q(q):
    p,r=g.pose(q);return g.observation(p,r)
def stable_stats(q):
    g.d.qpos[:6]=q;vals=[];angles=[]
    for x in stable:
        g.d.qpos[6:]=np.r_[x["robot_qpos"][6:8],x["target_pos_m"],x["target_quaternion_wxyz"]]
        g.mj.mj_kinematics(g.m,g.d);g.mj.mj_camlight(g.m,g.d)
        o=g.pr.sample(g.d); vals.append(o["fov_ratio"])
    settle()
    return dict(n=len(vals),first=s,last=e,min_fov=float(min(vals)),max_fov=float(max(vals)),all_20_24=all(.20<=v<=.24 for v in vals),all_21p5_22p5=all(.215<=v<=.225 for v in vals))
def bottomonly(o):
    if o is None:return False
    b=o["box_uvuv"];return b[0]>=-.5 and b[1]>=-.5 and b[2]<=g.w-.5 and b[3]>g.h-.5
def contactclear(o):return o is not None and o["joint_limits_ok"] and not o["unexpected_static_geom_contacts"]
def near(o):return abs(o["range_m"]-CFG["reference_distance_m"])<=CFG["near_range_halfwidth_m"]
def keys(o):
    if o is None:return {}
    return {k:o[k] for k in ("q_rad","T_world_tool0","camera_world_m","rotation_world_from_optical_cv","fov_ratio","full_area_px2","range_m","axial_m","width_px","height_px","target_center_uv_px","box_uvuv","unexpected_static_geom_contacts","finger_q_m")}

