"""One offline effective-model hypothesis. No parameter deployment."""
from pathlib import Path
import os,json,hashlib,importlib.util,sys,time
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from scipy.optimize import least_squares
P=Path(__file__).resolve().parent
read=lambda f:json.loads(Path(f).read_text())
sha=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
def save(f,v):
 with Path(f).open('x') as out:json.dump(v,out,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline only')
sys.addaudithook(offline)
plan=read(P/'FROZEN_PLAN.json');m=read(P/'TRAINING_MANIFEST.json')
assert m['plan_sha256']==sha(P/'FROZEN_PLAN.json')
for f,h in plan['sources'].items():assert sha(f)==h,f
for r in m['records']:
 for f,h in r['source_bindings'].items():assert sha(f)==h,f
audit=read(P/'identifiability.json');assert all(a['rank']==8 and a['condition']<1e6 for a in audit['audits'])
assert sha(m['source_urdf'])==m['source_urdf_sha256'] and sha(m['initial_X'])==m['initial_X_sha256']
metric_source=next(f for f in plan['sources'] if f.endswith('/audit_joint_metric_identifiability.py'))
s=importlib.util.spec_from_file_location('metric_effective_fit',metric_source);metric=importlib.util.module_from_spec(s);s.loader.exec_module(metric)
fk=metric.MetricFk(Path(m['source_urdf']).read_text());X0=np.array(read(m['initial_X'])['X_tool_camera_link'])
rows=[dict(q=np.array(r['q_rad']),C=np.array(r['T_camera_board']),fk=fk,group=r['group']) for r in m['records']]
def expand(z):return np.r_[z[:6],z[6],-z[6],0.,z[7]]
fun=lambda z:metric.centered_residual(rows,X0,expand(z),.1)
out=P/'result';out.mkdir()
save(P/'INVOCATION_CONSUMED.json',{'plan_sha256':sha(P/'FROZEN_PLAN.json'),'manifest_sha256':sha(P/'TRAINING_MANIFEST.json'),'script_sha256':sha(__file__),'scope':'Single diagnostic fit of declared effective-model hypothesis. No hardware zero claim or deployment.','time_ns':time.time_ns()})
start=time.monotonic()
fit=least_squares(fun,np.zeros(8),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
z=fit.x;X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=metric.matrix(metric.Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
off=np.array([0,z[6],-z[6],0,z[7],0])
assert np.isfinite(X).all() and abs(np.linalg.det(X[:3,:3])-1)<1e-8
candidate={'X_tool_camera_link':X.tolist(),'effective_offsets_deg':off.tolist(),'parameter_vector_eight':z.tolist(),'fit_calls':1,'solver_success':bool(fit.success),'solver_status':int(fit.status),'solver_message':fit.message,'cost':float(fit.cost),'nfev':int(fit.nfev),'wall_sec':time.monotonic()-start,'scope':'Independent effective model hypothesis, not hardware zero determination, not accepted or deployed.','plan_sha256':sha(P/'FROZEN_PLAN.json'),'manifest_sha256':sha(P/'TRAINING_MANIFEST.json'),'acceptance_eligible':False}
save(out/'candidate_frozen.json',candidate)
J=metric.central_jacobian(fun,z,.001);_,sv,_=np.linalg.svd(J,full_matrices=False)
save(out/'fit_audit.json',{'singular_values':sv.tolist(),'rank':int(sum(sv>max(sv[0]*1e-7,1e-6))),'condition':float(sv[0]/sv[-1]),'training_stations':len(rows),'physical_commands':0,'fit_calls':1})
print(json.dumps(candidate));print('SHA256',sha(out/'candidate_frozen.json'))
