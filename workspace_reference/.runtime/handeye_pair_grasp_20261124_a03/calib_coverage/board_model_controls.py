"""Freeze RGB board poses and measured q, compare the two hand-eye/URDF pairs and crossovers."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

P=Path(__file__).resolve().parent
R=P.parents[2]
W=R/'.worktrees/protocol-v3-upgrade'
sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
A=M/'handeye_current_assembly_recalibration_20261124T053323520581Z/sources/handeye_current_wide_joint_20261124_a01'
load=lambda p:json.loads(p.read_bytes())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
cfgfile=P.parent/'plane_model_controls.json'
cfg=load(cfgfile)
frozen=load(A/'FROZEN_PLAN.json')
planpath=Path(frozen['input_plan'])
assert sha(planpath)==frozen['input_plan_sha256']
plan=load(planpath)
q=[(g,r,planpath) for g in ('training','heldout') for r in plan[g]]
for f in sorted((A/'external_return').glob('*.json')):
    q.append(('prospective_return',load(f),f))
assert len(q)==116
hashes={}
for g,r,f in q:
    for name,value in r.get('source_bindings',r.get('sources')).items():
        if name not in hashes:
            hashes[name]=sha(Path(name))
        assert hashes[name]==value, name
snapshot=M/'handeye_pair_deployment_20261124_a01/parameters.before.json'
before=load(snapshot)
model_dir=W/'.runtime/candidate_models/current_assembly_20261124_a01'
new_model_file=model_dir/'current_assembly_effective78.urdf'
xml={'old':before['/robot_description'],'new':new_model_file.read_text()}
models={}
for label,txt in xml.items():
    assert hashlib.sha256(txt.encode()).hexdigest()==cfg['model_sha256'][label]
    models[label]=SerialUrdfFk(txt,[f'Joint{i}' for i in range(1,7)])
assert before['/handeye']==cfg['tool_camera_config']['old']
X={}
for label,v in cfg['tool_camera_config'].items():
    assert (v['base_frame'],v['parent_frame'],v['child_frame'])==('base_link','tool0','camera_link')
    T=np.eye(4);T[:3,3]=v['translation_xyz']
    T[:3,:3]=Rotation.from_quat(v['rotation_xyzw']).as_dcm()
    X[label]=T
plan_eye=np.array(load(A/'candidate_frozen.json')['X_tool_camera_link'])
assert np.max(np.abs(X['new']-plan_eye))<1.e-12
centre=np.array([.09,.0675,0.,1.])
grid=np.array([[x,y,0.,1.] for x in (0.,.09,.18) for y in (0.,.0675,.135)])
def ref_from_train(transforms):
    t=np.eye(4); t[:3,3]=np.mean(transforms[:,:3,3],axis=0)
    qs=Rotation.from_dcm(transforms[:,:3,:3]).as_quat()
    _,ev=np.linalg.eigh(qs.T@qs)
    t[:3,:3]=Rotation.from_quat(ev[:,-1]).as_dcm()
    return t
def stats(x):
    return dict(n=len(x),p50=float(np.percentile(x,50)),p95=float(np.percentile(x,95)),maximum=float(max(x)))
archive=load(A/'evaluation_final.json')
expected={(r['station'],r['stamp_ns']):r['scores'] for r in archive['rows']}
results={}
parity={}
all_rows=[]
for model,m_fk in models.items():
 for handeye,m_x in X.items():
    name=model+'URDF_'+handeye+'Eye'
    Ts=np.array([m_fk(np.asarray(r['q_rad']))@m_x@np.array(r['T_camera_board']) for _,r,_ in q])
    ref=ref_from_train(Ts[[i for i,(g,r,f) in enumerate(q) if g=='training']])
    val=[]
    for T,(g,r,_) in zip(Ts,q):
        d=dict(center_mm=float(np.linalg.norm((T@centre-ref@centre)[:3])*1000),
            rotation_deg=float(np.degrees(np.linalg.norm(Rotation.from_dcm(ref[:3,:3].T@T[:3,:3]).as_rotvec()))),
            nine_max_abs_normal_mm=float(np.max(np.abs((T@grid.T-ref@grid.T)[:3,:].T @ ref[:3,2]))*1000))
        if model==handeye:
            std=expected[r['station'],r['stamp_ns']]['paired_effective78' if model=='new' else 'deployed']
            parity[name]=max(parity.get(name,0),max(abs(v-std[k]) for k,v in d.items()))
        val.append((g,d))
        if g!='training':
            all_rows.append(dict(cohort=g,station=r['station'],stamp_ns=r['stamp_ns'],configuration=name,**d))
    results[name]={group:{k:stats([d[k] for g,d in val if g==group]) for k in val[0][1]} for group in ('heldout','prospective_return')}
assert all(k<1e-8 for k in parity.values()),parity
tmp=dict(archived_baseline_reproduced=parity,
    method='No fit. Each combination uses its own 78-station chordal-rotation and mean-origin board reference, evaluated separately on 9 held out and 29 prospective return.',
    base_frame='base_link unchanged, tool0<-camera_link, nominal manufactured geometry in each selected URDF; no free base transform.',
    tensors='A=base_link<-tool0 FK(measured q), X=tool0<-camera_link, B=camera_link<-board from rectified RGB ChArUco. Comparison output is A@X@B.',
    source_hashes=dict(active_configuration=sha(cfgfile),before_snapshot=sha(snapshot),new_model=sha(new_model_file),frozen_rgb_plan=sha(planpath),archived_evaluation=sha(A/'evaluation_final.json')),
    checked_frozen_raw_source_bindings=len(hashes),model_hashes=cfg['model_sha256'],results=results,rows=all_rows)
(P/'board_model_controls.json').write_text(json.dumps(tmp,indent=2))
for n,v in results.items():
 print(n, {g:[round(z['p50'],3) for z in vv.values()]+[round(z['p95'],3) for z in vv.values()] for g,vv in v.items()})
print('parity',parity)
