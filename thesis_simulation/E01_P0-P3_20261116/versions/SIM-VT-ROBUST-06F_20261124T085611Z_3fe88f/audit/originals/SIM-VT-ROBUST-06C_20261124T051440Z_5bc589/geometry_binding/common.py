"""Read frozen static bench, collision roster and world coordinates. No integration."""
from pathlib import Path
import csv, hashlib, io, itertools, json, os, sys, struct
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
PREP=ROOT.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
RUNTIME=ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/configs/observation_vision.json'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,d):Path(p).write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def csvwrite(p,rows):
    with Path(p).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
parent_sums=dict((n,h) for h,n in (s.split('  ',1) for s in (PREP/'SHA256SUMS').read_text().splitlines()))
def bound(n):
    p=PREP/n
    if sha(p)!=parent_sums[n]:raise ValueError(n)
    return p
XML=bound('models/stop_bench/model.xml')
scene=json.loads(bound('models/stop_bench/scene_contract.json').read_text())
for filename,h in scene['asset_sha256'].items():
    assert sha(bound('models/stop_bench/assets/'+filename))==h
actual_runtime=json.loads(RUNTIME.read_text())
sys.path.insert(0,actual_runtime['mujoco_path'])
os.environ['MUJOCO_GL']='disable'
import mujoco as mj
assert mj.__version__=='3.2.3' and mj.get_mjcb_control() is None
model=mj.MjModel.from_xml_path(str(XML))
assert model.nq==model.nu==model.nv==8 and np.all(model.jnt_pos==0)
axes=[model.joint(j).name for j in range(8)]
data=mj.MjData(model)
config=json.loads((HERE/'domain_config.json').read_text())
center=np.array(json.loads((ROOT/'equilibrium/bound_candidate.json').read_bytes())['q8'])
lo=np.array(config['frozen_lower']); hi=np.array(config['frozen_upper'])
width=np.maximum(center-lo,hi-center)
assert np.all(lo<center) and np.all(center<hi)
assert np.all(lo>=model.jnt_range[:,0]) and np.all(hi<=model.jnt_range[:,1])
ids=[i for i in range(model.ngeom) if model.geom_contype[i] or model.geom_conaffinity[i]]
names=[];verts=[];faces=[]
for i in ids:
    if model.geom_type[i]==mj.mjtGeom.mjGEOM_MESH:
        z=model.geom_dataid[i]; names.append(model.mesh(int(z)).name)
        a,n=model.mesh_vertadr[z],model.mesh_vertnum[z]
        b,m=model.mesh_faceadr[z],model.mesh_facenum[z]
        verts.append(model.mesh_vert[a:a+n].astype(float));faces.append(model.mesh_face[b:b+m].copy())
    else:
        assert model.geom_type[i]==mj.mjtGeom.mjGEOM_BOX
        names.append(model.geom(i).name);verts.append(np.array(list(itertools.product(*[(-x,x) for x in model.geom_size[i]]))));faces.append(None)
assert len(names)==len(set(names))==17
pairs=[]
for r in csv.DictReader(bound('geometry/pair_roster.csv').open()):
    i,j=int(r['i']),int(r['j'])
    assert names[i]==r['a'] and names[j]==r['b']
    if r['relation']=='must_check':pairs.append((i,j))
assert len(pairs)==85
def fk(q):
    data.qpos[:]=q
    mj.mj_kinematics(model,data)
    assert data.time==0. and not data.ctrl.any() and not data.qvel.any()
    return data.geom_xmat[ids].reshape(-1,3,3).copy(),data.geom_xpos[ids].copy()
def native_input(path):
    with Path(path).open('wb') as f:
        f.write(struct.pack('<i',len(ids)))
        for i,(g,v,t) in enumerate(zip(ids,verts,faces)):
            if t is None:f.write(struct.pack('<i3d',0,*(2*model.geom_size[g])))
            else:
                f.write(struct.pack('<ii',len(v),len(t)))
                v.astype('<f8').tofile(f);t.astype('<i4').tofile(f)
    assert sha(path)==json.loads(bound('geometry/range_receipt.json').read_text())['compiled_geometry_stream_sha256']
