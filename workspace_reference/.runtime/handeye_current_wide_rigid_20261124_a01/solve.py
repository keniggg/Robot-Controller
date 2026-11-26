"""One standard rigid hand-eye recalibration using newly expanded current-assembly coverage."""
import os,sys,json,hashlib,importlib.util,itertools,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def load(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline recalibration only')
sys.addaudithook(offline)
metricpath=W/'.runtime/audit_joint_metric_identifiability.py';metric=load(metricpath,'wide_rigid_metric')
helper=load(R/'.runtime/handeye_diagnostic_current_mount_20261124_a02/frozen_math_helpers.py','wide_rigid_helpers');cv2=helper.cv2;cv2.setNumThreads(1)
manifest=R/'.runtime/handeye_effective_model8_20261124_a01/TRAINING_MANIFEST.json';m=read(manifest)
train=list(m['records']);held=list(m['heldout']);external=R/'.runtime/handeye_effective_model8_external_20261124_a01'
for f in sorted(external.glob('handeye_j3_adaptive_20261124T044740604678Z_s*.json')):
 r=read(f);train.append(dict(station=r['station'],group='board_20261124',role='new_wide_rigid_training',q_rad=r['q_rad'],T_camera_board=r['T_camera_board'],stamp_ns=r['stamp_ns'],source_bindings=r['sources'],source_record=str(f)))
assert len(train)==78 and len(set(r['stamp_ns'] for r in train))==78
for f in sorted(external.glob('handeye_wide_second_axis_reorder*.json')):
 r=read(f);held.append(dict(station=r['station'],group='board_20261124',role='heldout',q_rad=r['q_rad'],T_camera_board=r['T_camera_board'],stamp_ns=r['stamp_ns'],source_bindings=r['sources']))
assert len(held)==9
for r in train+held:
 for f,h in r['source_bindings'].items():assert sha(f)==h,f
assert sha(m['source_urdf'])==m['source_urdf_sha256']
fk=metric.MetricFk(Path(m['source_urdf']).read_text());A=[fk(np.array(r['q_rad'])) for r in train];B=[np.array(r['T_camera_board']) for r in train]
va=[];vb=[];tt=[]
for i,j in itertools.combinations(range(len(A)),2):
 a=np.linalg.solve(A[j],A[i]);b=B[j]@np.linalg.inv(B[i]);va.append(metric.from_matrix(a[:3,:3]).as_rotvec());vb.append(metric.from_matrix(b[:3,:3]).as_rotvec());tt.append(a[:3,:3]-np.eye(3))
sa=np.linalg.svd(va,compute_uv=False);sb=np.linalg.svd(vb,compute_uv=False);st=np.linalg.svd(np.vstack(tt),compute_uv=False);sm=np.linalg.svd(np.array(vb).T@np.array(va),compute_uv=False)
assert sa[1]>sa[0]*1e-7 and sb[1]>sb[0]*1e-7 and st[-1]>st[0]*1e-7 and sm[-1]>sm[0]*1e-7
sources={str(p):sha(p) for p in [Path(__file__),manifest,metricpath,Path(m['source_urdf']),external/'RESULTS.json']}
save(P/'FROZEN_PLAN.json',dict(scope='User requests current mechanical assembly only. Prior historical successes retained as historical audit, not current acceptance veto; no physical structural change claimed. Pure rigid X only; existing URDF, controller zeros and camera unchanged.',method='One native OpenCV CALIB_HAND_EYE_PARK call',frames='A=base_link<-tool0; B=camera_link<-board; X=tool0<-camera_link, metres',training=train,heldout=held,role_change='20 high-J3 stations were holdout of effective8 and now explicitly included for a NEW independent rigid fit. They are not holdout for this fit.',prospective_validation='Entire new handeye_return_repeat_20261124T051516896685Z batch and final exact-return passive station excluded from fitting. Nine original holdouts retained. No role changes after results.',observability=dict(rotation_a_sv=sa.tolist(),rotation_b_sv=sb.tolist(),translation_sv=st.tolist(),park_sv=sm.tolist()),sources=sources,physical_commands=0))
save(P/'INVOCATION_CONSUMED.json',dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),calls=1,time_ns=time.time_ns()))
start=time.monotonic();rot,trans=cv2.calibrateHandEye([a[:3,:3] for a in A],[a[:3,3] for a in A],[b[:3,:3] for b in B],[b[:3,3] for b in B],method=cv2.CALIB_HAND_EYE_PARK)
X=np.eye(4);X[:3,:3]=rot;X[:3,3]=np.array(trans).ravel();assert np.isfinite(X).all() and abs(np.linalg.det(rot)-1)<1e-8
save(P/'candidate_frozen.json',dict(X_tool_camera_link=X.tolist(),method='OpenCV.CALIB_HAND_EYE_PARK',plan_sha256=sha(P/'FROZEN_PLAN.json'),source_urdf_sha256=m['source_urdf_sha256'],training_count=78,heldout_count=9,solver_calls=1,wall_sec=time.monotonic()-start,effective_offsets_deg=[0]*6,deployed=False,acceptance_eligible=False))
print('CANDIDATE',sha(P/'candidate_frozen.json'),X.tolist(),flush=True)
