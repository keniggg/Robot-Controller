"""Same frozen effective8 hypothesis, updated current-wide training; return route stays external."""
import os,sys,json,hashlib,importlib.util,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from scipy.optimize import least_squares
P=Path(__file__).resolve().parent;R=P.parents[1];W=R/'.worktrees/protocol-v3-upgrade'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline fit only')
sys.addaudithook(offline)
wide=R/'.runtime/handeye_current_wide_rigid_20261124_a01/FROZEN_PLAN.json';plan=read(wide);train=plan['training'];assert len(train)==78
for r in train+plan['heldout']:
 for f,h in r['source_bindings'].items():assert sha(f)==h,f
mf=W/'.runtime/audit_joint_metric_identifiability.py';s=importlib.util.spec_from_file_location('current_wide_metric',mf);metric=importlib.util.module_from_spec(s);s.loader.exec_module(metric)
urdf=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf';fk=metric.MetricFk(urdf.read_text());park=R/'.runtime/handeye_park_preparation_20261124T035758092248Z/result/candidate_frozen.json';X0=np.array(read(park)['X_tool_camera_link'])
rows=[dict(q=np.array(r['q_rad']),C=np.array(r['T_camera_board']),fk=fk,group='board_20261124') for r in train]
expand=lambda z:np.r_[z[:6],z[6],-z[6],0.,z[7]]
fun=lambda z:metric.centered_residual(rows,X0,expand(z),.1)
J=metric.central_jacobian(fun,np.zeros(8),.001);sv=np.linalg.svd(J,compute_uv=False);assert sv[-1]>sv[0]*1e-7
save(P/'FROZEN_PLAN.json',dict(scope='Current-assembly paired effective-kinematic/hand-eye candidate only, not hardware zero determination. No deployed model/calibration change.',hypothesis='Same effective8 fixed in previous independent diagnostic: X6 plus q2+delta,q3-delta,q5+gamma; q1/q4/q6 fixed zero. No method/weight selection from return data.',input_plan=str(wide),input_plan_sha256=sha(wide),training_count=78,heldout_count=9,prospective_validation=plan['prospective_validation'],objective='Original centered_residual mm plus rotation/.1deg',initial='Prior frozen PARK X; effective offsets0',solver='one least_squares 3-point, max150 xtol/ftol/gtol1e-10',sources={str(p):sha(p) for p in [Path(__file__),mf,urdf,park,wide]},sv_initial=sv.tolist()))
save(P/'INVOCATION_CONSUMED.json',dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),fit_calls=1,time_ns=time.time_ns()))
start=time.monotonic();f=least_squares(fun,np.zeros(8),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10);z=f.x
X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=metric.matrix(metric.Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
sv=np.linalg.svd(metric.central_jacobian(fun,z,.001),compute_uv=False)
save(P/'candidate_frozen.json',dict(X_tool_camera_link=X.tolist(),effective_offsets_deg=[0,float(z[6]),float(-z[6]),0,float(z[7]),0],parameter_vector_eight=z.tolist(),solver_success=bool(f.success),solver_status=int(f.status),nfev=int(f.nfev),cost=float(f.cost),wall_sec=time.monotonic()-start,sv_final=sv.tolist(),plan_sha256=sha(P/'FROZEN_PLAN.json'),source_urdf_sha256=sha(urdf),deployed=False,acceptance_eligible=False))
print('CANDIDATE',sha(P/'candidate_frozen.json'),'offsets',read(P/'candidate_frozen.json')['effective_offsets_deg'],flush=True)
