"""Single predeclared offline refit; held-out grasp planes remain untouched."""
import hashlib
import itertools
import json
from pathlib import Path
import sys
import tarfile
import numpy as np
from scipy.optimize import least_squares

BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
E=BASE/'gen36_visual_relative_pose_20261121_a01'
PRIOR=BASE/'gen36_handeye_refit_crosscheck_20261121_a01'
sys.path.insert(0,str(PRIOR/'inputs'))
from compare_frozen_pairs import CENTER,EVID,MODELS,OPT,metric,scale_plane,sha
plan=json.loads((E/'automatic_refit_plan.json').read_text())
assert sha(E/'automatic_refit_plan.json')=='4baeb95c7b5e3ff013c8da440eab7cc051fbae32836845f70acd4d04f51c604d'
output=Path(sys.argv[1]);assert not output.exists()
sources={};train=[];manual_validation=[]
def read(path):
    sources[str(path)]=sha(path);return json.loads(path.read_text())
urdf,urdfsha,eye,eyesha=MODELS['deployed']
assert sha(urdf)==urdfsha and sha(eye)==eyesha
fk=metric.MetricFk(urdf.read_text());X0=metric.handeye(eye)[0]
sources[str(urdf)]=urdfsha;sources[str(eye)]=eyesha
def avg(T):
    T=np.array(T);r=np.eye(4);r[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(T[:,:3,:3])));r[:3,3]=np.median(T[:,:3,3],axis=0);return r
for i in range(1,6):
    path=PRIOR/'inputs'/('station%d.json'%i);d=read(path)
    good=[r for r in d['rows'] if r['qualified_rgb']]
    q=np.array(good[0]['accepted_before_q_rad'])[:6]
    assert len(good)>=8 and all(np.allclose(q,np.array(r['accepted_before_q_rad'])[:6],rtol=0,atol=1e-12) for r in good)
    C=OPT@avg([r['T_optical_board'] for r in good])
    np.testing.assert_allclose(fk(q)@X0@OPT,good[0]['T_base_optical'],atol=1e-7,rtol=0)
    row=dict(q=q,C=C,fk=fk,group=('recent_manual',),role='training' if i<=4 else 'validation',capture=str(path))
    (train if i<=4 else manual_validation).append(row)
older=sorted((EVID/'board_observations').glob('*/offline_quality/comparison.json'))
assert len(older)==3
for path in older:
    rows=read(path)['stations'][-1]['rows'];assert len(rows)==8 and all(r['qualified_rgb'] for r in rows)
    q=np.array(rows[0]['accepted_before_q_rad'])[:6]
    assert all(np.allclose(q,np.array(r['accepted_before_q_rad'])[:6],rtol=0,atol=1e-12) for r in rows)
    C=OPT@avg([r['T_optical_board'] for r in rows])
    train.append(dict(q=q,C=C,fk=fk,group=('older_manual',),role='training',capture=str(path)))
automatic=[]
for name in ['automatic_stations_c01_c10.json','automatic_stations_c11_c14.json']:
    d=read(E/name)
    for source,digest in d['sources'].items():
        # Full bags were hashed during extraction; verify lightweight sources again.
        if not source.endswith('.bag'):assert sha(Path(source))==digest
        sources[source]=digest
    for r in d['stations']:
        np.testing.assert_allclose(r['T_tool_camera'],X0,rtol=0,atol=1e-10)
        automatic.append(r)
        train.append(dict(q=np.array(r['q_rad']),C=np.array(r['T_camera_board']),fk=fk,
                          group=('automatic_current',),role='training',capture=r['source']))
assert [r['index'] for r in automatic]==plan['training']['automatic_station_indices']
assert len(train)==21
bound=np.array(plan['parameter_bounds_abs'],dtype=float)
residual=lambda z:metric.centered_residual(train,X0,z,plan['orientation_unit_deg'])
J=metric.central_jacobian(residual,np.zeros(10),.001);sing=np.linalg.svd(J,compute_uv=False)
threshold=max(sing[0]*1e-7,1e-6);rank=int(np.sum(sing>threshold))
assert rank==10 and sing[0]/sing[-1]<1e6,('not identifiable',rank,sing)
print('rank',rank,'condition',float(sing[0]/sing[-1]),flush=True)
hand=least_squares(lambda z:residual(np.r_[z,np.zeros(4)]),np.zeros(6),bounds=(-bound[:6],bound[:6]),
                   jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
assert hand.success
joint=metric.fit_training(train,X0,.1);assert joint['success']
fits={'unchanged':np.zeros(10),'handeye_only':np.r_[hand.x,np.zeros(4)],'handeye_joint_zeros':np.array(joint['z'])}

# Same physical camera-space planes/footprint as the previous six-case audit.
audit=BASE/'gen36_coordinate_chain_audit_20261121_a01'
curr=read(audit/'current_witnesses.json');history=read(audit/'historical_witnesses.json')
motion=EVID/'supplements/gen36_a04_camera_motion_and_history.tar.gz';sources[str(motion)]=sha(motion)
with tarfile.open(motion) as ar:poses=json.load(ar.extractfile('gen36_a04_motion_plane.json'))
a04=read(EVID/'perception/replay.json')
def old_cam(q):return fk(q)@X0
def case(q0,q1,base0,base1,footprint):
    b0,b1=scale_plane(np.array(base0)),scale_plane(np.array(base1))
    return np.array(q0)[:6],np.array(q1)[:6],old_cam(q0).T@b0,old_cam(q1).T@b1,np.asarray(footprint)@np.linalg.inv(old_cam(q0)).T
w=np.column_stack(([curr['anchor_position'],*curr['anchor_footprint']],np.ones(1+len(curr['anchor_footprint']))))
q0,q1=curr['anchor_feedback_rad'],curr['actual_stationary']['accepted_positions_rad']
cases={'bare_table':[case(q0,q1,curr['anchor_plane'],np.linalg.solve(old_cam(q1).T,f['plane_camera']),w) for f in curr['rows']]}
q0=poses['at_ref_stamp']['q_accepted'];qby={r['t']:r['q_accepted'] for r in poses['frames']}
w=np.column_stack(([a04['anchor'],*a04['footprint']],np.ones(1+len(a04['footprint']))))
cases['black_mat_a04']=[case(q0,qby[r['source_ns']],a04['immutable_plane'],r['plane_base'],w) for r in a04['rows'] if r['observed']]
for phase in history['cases']:
    for r in phase['rows']:
        if 'deployed_mm' in r and not phase['phase'].startswith('bootstrap'):
            cases['history_'+str(r['source_stamp_ns'])]=[case(r['joint_positions_anchor_rad'],r['joint_positions_arrival_rad'],r['reference_plane'],r['observed_plane'],r['homogeneous_footprint'])]
assert len(cases)==6
def matrices(z):
    X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=metric.matrix(metric.Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
    return X,np.r_[0,np.deg2rad(z[6:]),0]
def score(z):
    X,off=matrices(z);scores={}
    for name,rows in cases.items():
        v=[]
        for q0,q1,c0,c1,w0 in rows:
            rel=np.linalg.solve(fk(q0+off)@X,fk(q1+off)@X)
            aligned=np.linalg.solve(rel.T,c1)
            if c0[:3]@aligned[:3]<0:aligned=-aligned
            v.append(float(1000*np.max(abs(w0@(aligned-c0)))))
        scores[name]=dict(count=len(v),max_mm=max(v),min_mm=min(v),passes_7mm=sum(x<=7 for x in v),per_frame_mm=v)
    return scores
results={}
for name,z in fits.items():
    scores=score(z);X,off=matrices(z)
    validation_rows=[r for r in train if r['group']==('recent_manual',)]+manual_validation
    metrics=metric.metrics(validation_rows,X0,z)
    poses_out=metric.predict(validation_rows,X0,z)
    centers=np.array([T@CENTER for T in poses_out])[:,:3]
    results[name]=dict(z=z.tolist(),T_tool_camera=X.tolist(),joint_offset_rad=off.tolist(),
                      training=metric.metrics(train,X0,z),manual_station5_to_train_mean_mm=float(np.linalg.norm(centers[-1]-centers[:-1].mean(axis=0))*1000),
                      regression=scores,all_regression_cases_pass=all(r['max_mm']<=7 for r in scores.values()),
                      at_bound=[n for n,x,b in zip(metric.NAMES,z,bound) if abs(x)>=.99*b])
    print(name,'params',np.round(z,5).tolist(),'regression_mm',{k:round(v['max_mm'],3) for k,v in scores.items()},flush=True)
prior=read(PRIOR/'evaluation.json');baseline=next(r for r in prior['results'] if r['label']=='current')['case_scores']
for key,val in baseline.items():assert abs(val['max_mm']-results['unchanged']['regression'][key]['max_mm'])<1e-6
sources[str(Path(__file__).resolve())]=sha(Path(__file__))
sources[str(Path(metric.__file__))]=sha(Path(metric.__file__))
out=dict(plan_sha256=sha(E/'automatic_refit_plan.json'),rank=rank,condition=float(sing[0]/sing[-1]),singular_values=sing.tolist(),
         train=[{k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in r.items() if k!='fk'} for r in train],
         handeye_fit=dict(success=bool(hand.success),nfev=int(hand.nfev),message=hand.message),joint_fit=joint,
         results=results,sources=sources,physical_steps=0,production_changed=False,
         pending='Prospective c15-c26 excluded; require separate comparison and wider pose coverage. Historical regressions are already examined data.')
with output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
