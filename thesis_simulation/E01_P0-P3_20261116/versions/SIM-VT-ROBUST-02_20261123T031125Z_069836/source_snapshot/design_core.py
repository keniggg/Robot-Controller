"""Original measured wrist optics, frozen mesh FK, traceable source and trajectory identities."""
from pathlib import Path
import csv, hashlib,json,sys
import numpy as np
from scipy.spatial import ConvexHull

D=Path(__file__).resolve().parents[1]; V=D.parent
P=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
OLD=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
OPT=V/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'
R=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
BASE=P/'plans/path_SMALL_CORRECTION'
def read(p):return json.loads(p.read_bytes())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()
def save(p,v):
    with p.open('x') as f:json.dump(v,f,allow_nan=False,indent=2,ensure_ascii=False);f.write('\n')
def csv_write(p,rows):
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def checked():
    paths=[BASE/'offline_reference.npz',BASE/'segments.json',BASE/'receipt.json',BASE/'original_native_plan.json',P/'candidate_poses/shortlist.json',P/'results/decision.json',P/'error_sets/definitions.json',P/'error_sets/sets.npz',P/'geometry/pose_geometry_inputs.json',OLD/'audit/init/independent_camera_settled/observed_start.json',P/'scripts/path_retime.py',OLD/'plans/native_formal_reference.json',OPT/'source_snapshot/geometric_pair.py',OPT/'configs/geometric_match_protocol.json',R/'source_snapshot/native/reappear_geometry.py',R/'models/frozen_scene/model.xml',R/'configs/observation_vision.json',R/'evidence/historical_nominal_carton_pose.json']
    paths+=list((R/'models/frozen_scene/assets').glob('*'));index={};out={}
    for p in paths:
        base=V/p.relative_to(V).parts[0]
        if base not in index:
            index[base]={a[1].lstrip('./'):a[0] for row in (base/'SHA256SUMS').read_text().splitlines() if len(a:=row.split('  ',1))==2}
        h=sha(p);assert index[base][str(p.relative_to(base))]==h,p;out[str(p)]=h
    return out
def data():
    with np.load(BASE/'offline_reference.npz',allow_pickle=False) as z:q=z['q8'];phase=z['phase'].astype(str);t=z['time_s']
    with np.load(P/'error_sets/sets.npz',allow_pickle=False) as z:errs={k:z[k] for k in z.files}
    start=read(OLD/'audit/init/independent_camera_settled/observed_start.json')
    chosen=read(P/'candidate_poses/shortlist.json');A=np.array(next(x['q_rad'] for x in chosen['candidates'] if x['name']=='SMALL_CORRECTION'));B=np.array(chosen['original_B']['q_rad'])
    assert np.all(q[phase=='hold_A',:6]==A) and np.all(q[phase=='hold_B',:6]==B)
    assert np.all(q[:,6:]==[-.025,.025]) and np.array_equal(t,np.arange(len(t))*.002) and len(q)==36758
    return q,phase,t,errs,start,A,B
class Geometry:
    def __init__(self,st):
        sys.path.insert(0,str(OPT/'source_snapshot'));import geometric_pair as g
        self.g=g;m=g.m;d=g.d
        d.qpos[:]=st['qpos'];d.qpos[6:8]=st['ctrl'][6:8];self.ctrl_at_init=d.ctrl.copy()
        g.mj.mj_kinematics(m,d);g.mj.mj_camlight(m,d)
        g.tar=d.xpos[g.pr.body].copy()
        g.vertices=np.vstack((g.pr.box@d.geom_xmat[g.pr.geom].reshape(3,3).T+d.geom_xpos[g.pr.geom],g.pr.skin@d.xmat[g.pr.body].reshape(3,3).T+g.tar))
        self.fingers=[]
        for n in ('Link7','Link8'):
            gi,=[i for i in range(m.ngeom) if m.geom_bodyid[i]==m.body(n).id and (m.geom_contype[i] or m.geom_conaffinity[i])]
            mid=m.geom_dataid[gi];off=m.mesh_vertadr[mid];verts=m.mesh_vert[off:off+m.mesh_vertnum[mid]].astype(float)
            self.fingers.append((gi,verts[ConvexHull(verts).vertices]))
        self.boxes=[]
        for n in ('carton_work_support_geom','target_obb'):
            bi=m.geom(n).id;self.boxes.append((d.geom_xpos[bi].copy(),d.geom_xmat[bi].reshape(3,3).copy(),m.geom_size[bi].copy()))
    def pose(self,q):
        g=self.g;d=g.d;d.qpos[:6]=q;g.mj.mj_kinematics(g.m,d);g.mj.mj_camlight(g.m,d)
    def optical(self,q):
        g=self.g;self.pose(q);return g.observation(g.d.cam_xpos[g.camera],g.d.cam_xmat[g.camera].reshape(3,3)@g.glcv)
    def gaps(self,q):
        # Compute exact compiled finger hull coordinates, then lower bounds to finite OBBs.
        g=self.g;d=g.d;d.qpos[:6]=q;g.mj.mj_kinematics(g.m,d)
        gaps=[];mins=[]
        for gi,vs in self.fingers:
            w=vs@d.geom_xmat[gi].reshape(3,3).T+d.geom_xpos[gi];mins.append(np.min(w[:,2]))
            for p,r,size in self.boxes:
                v=(w-p)@r;dv=np.maximum(v.min(0)-size,-size-v.max(0))
                gaps.append(float(np.linalg.norm(np.maximum(dv,0))))
        return gaps,min(mins)
def duration(a,b,vc,ac):
    v=max(1.875*abs(b-a)/vc);acc=np.sqrt(max(10/np.sqrt(3)*abs(b-a)/ac))
    return int(np.ceil(max(.5,1.005*v,1.005*acc)/.002-1e-10))
