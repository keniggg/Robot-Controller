"""Offline frozen-input comparison; never writes deployable calibration/config."""
import hashlib,json,sys,tarfile,time
from pathlib import Path
import numpy as np
import scipy
from scipy.optimize import least_squares
BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=BASE/'gen36_offline_resume_20261121_a02'
PRIOR=BASE/'gen36_handeye_refit_crosscheck_20261121_a01'
sys.path.insert(0,str(PRIOR/'inputs'))
from compare_frozen_pairs import CENTER,EVID,MODELS,OPT,metric,scale_plane,sha
plan=json.loads((N/'canonical_refit_plan.json').read_text())
sources={}
def read(path):
    digest=sha(path)
    if str(path) in plan['inputs']:assert digest==plan['inputs'][str(path)]
    sources[str(path)]=digest
    return json.loads(path.read_text())
for p,h in plan['inputs'].items():assert sha(Path(p))==h
urdf,uh,eye,eh=MODELS['deployed'];assert sha(urdf)==uh and sha(eye)==eh
sources.update({str(urdf):uh,str(eye):eh})
fk=metric.MetricFk(urdf.read_text());X0=metric.handeye(eye)[0]
def avg(T):
    T=np.asarray(T);a=np.eye(4);a[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(T[:,:3,:3])));a[:3,3]=np.median(T[:,:3,3],axis=0);return a
rows=[]
manual=read(N/'manual_pixel_center_recompute.json')
for r in manual['stations']:
    original=read(Path(r['source']));good=[x for x in original['rows'] if x['qualified_rgb']]
    q=np.asarray(good[0]['accepted_before_q_rad'])[:6]
    assert all(np.allclose(q,np.asarray(x['accepted_before_q_rad'])[:6],atol=1e-12,rtol=0) for x in good)
    assert len(good)==len(r['rows'])
    C=OPT@avg([x['T_optical_board_corrected'] for x in r['rows']])
    rows.append(dict(q=q,C=C,fk=fk,group=('manual',),role='training' if r['station']<=4 else 'validation',capture='manual_%d'%r['station']))
for i in list(range(1,36))+list(range(37,44)):
    directory='canonical_c01_c35' if i<36 else 'canonical_c37_c43'
    r=read(N/directory/('station_c%02d.json'%i));assert r['status']=='qualified'
    np.testing.assert_allclose(r['T_tool_camera'],X0,atol=1e-10,rtol=0)
    rows.append(dict(q=np.asarray(r['q_rad']),C=np.asarray(r['T_camera_board']),fk=fk,group=('automatic',),
                     role='training' if i<=14 else 'validation',capture='c%02d'%i))
train=[r for r in rows if r['role']=='training'];valid=[r for r in rows if r['role']=='validation']
assert len(train)==18 and len(valid)==29
bound=np.asarray(plan['bounds_abs']);residual=lambda z:metric.centered_residual(train,X0,z,.1)
sing=np.linalg.svd(metric.central_jacobian(residual,np.zeros(10),.001),compute_uv=False)
rank=int(np.sum(sing>max(sing[0]*1e-7,1e-6)));assert rank==10 and sing[0]/sing[-1]<1e6
start=time.monotonic()
hand=least_squares(lambda z:residual(np.r_[z,np.zeros(4)]),np.zeros(6),bounds=(-bound[:6],bound[:6]),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
joint=metric.fit_training(train,X0,.1)
assert hand.success and joint['success']
fits={'unchanged':np.zeros(10),'handeye_only':np.r_[hand.x,np.zeros(4)],'handeye_joint_zeros':np.asarray(joint['z'])}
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
    pred=metric.predict(rows,X0,z);validation=[]
    for i,r in enumerate(rows):
        if r['role']!='validation':continue
        matched=[j for j,t in enumerate(rows) if t['role']=='training' and t['group']==r['group']]
        tc=np.asarray([pred[j]@CENTER for j in matched]).mean(axis=0)
        tr=metric.rotation_mean(metric.from_matrix(np.asarray([pred[j][:3,:3] for j in matched])))
        rotation=float(np.linalg.norm((tr.inv()*metric.from_matrix(pred[i][:3,:3])).as_rotvec())*180/np.pi)
        validation.append(dict(capture=r['capture'],group=r['group'],center_distance_to_training_mean_mm=float(np.linalg.norm((pred[i]@CENTER-tc)[:3])*1000),rotation_to_training_mean_deg=rotation))
    scores=score(z)
    results[name]=dict(z=z.tolist(),training=metric.metrics(train,X0,z),validation=validation,
        regression=scores,all_six_regressions_pass=all(x['max_mm']<=7 for x in scores.values()),
        bounds_hit=[n for n,x,b in zip(metric.NAMES,z,bound) if abs(x)>=.99*b])
    auto=[x['center_distance_to_training_mean_mm'] for x in validation if x['group']==('automatic',)]
    results[name]['automatic_validation_summary']=dict(n=len(auto),median_mm=float(np.median(auto)),p95_mm=float(np.percentile(auto,95)),max_mm=max(auto))
    print(name,json.dumps(dict(z=z.tolist(),validation=results[name]['automatic_validation_summary'],regression_max_mm={k:v['max_mm'] for k,v in scores.items()},bounds_hit=results[name]['bounds_hit'])),flush=True)
prior=read(PRIOR/'evaluation.json');baseline=next(r for r in prior['results'] if r['label']=='current')['case_scores']
for k,v in baseline.items():assert abs(v['max_mm']-results['unchanged']['regression'][k]['max_mm'])<1e-6
out=dict(scope='Offline diagnostic only; no deployment or device access',plan_sha256=sha(N/'canonical_refit_plan.json'),
    rank=rank,condition=float(sing[0]/sing[-1]),singular_values=sing.tolist(),train_count=len(train),validation_count=len(valid),
    training_captures=[r['capture'] for r in train],validation_captures=[r['capture'] for r in valid],
    handeye_fit=dict(success=bool(hand.success),nfev=int(hand.nfev)),joint_fit=joint,results=results,sources=sources,
    code={str(Path(__file__).resolve()):sha(Path(__file__)),str(Path(metric.__file__)):sha(Path(metric.__file__))},
    software=dict(python=sys.version,numpy=np.__version__,scipy=scipy.__version__),elapsed_sec=time.monotonic()-start,
    commands_sent=0,production_changed=False,
    limitations=plan['limitations'])
with (N/'canonical_refit_results.json').open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
