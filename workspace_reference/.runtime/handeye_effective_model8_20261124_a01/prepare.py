"""Freeze one effective-model hypothesis without fitting or hardware access."""
import json,hashlib,importlib.util,sys,os,math
from pathlib import Path
import numpy as np
os.environ['OPENBLAS_NUM_THREADS']='1'
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
read=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(n,d):
 with (P/n).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(offline)
metric_path=W/'.runtime/audit_joint_metric_identifiability.py'
spec=importlib.util.spec_from_file_location('effective_metric',metric_path);metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
base=R/'.runtime/handeye_park_preparation_20261124T035758092248Z'
inputs=base/'solver_inputs.json';park=base/'result/candidate_frozen.json'
assert sha(park)=='a76a21a1e7a627d3efaf7441f44ee56a1663f5d0fd3274540417904ec58d458b'
existing=read(inputs)['records'];train=[];held=[]
for row in existing:
 if row['status']!='available' or row['group']!='board_20261124':continue
 for p,h in row['source_bindings'].items():assert sha(p)==h
 item=dict(station=row['station'],role=row['role'],group=row['group'],q_rad=row['q_rad'],stamp_ns=row['stamp_ns'],T_camera_board=row['T_camera_board'],source_bindings=row['source_bindings'],source_record=str(inputs))
 (train if row['role']=='training' else held).append(item)
assert len(train)==30
raw_sources={str(metric_path):sha(metric_path),str(inputs):sha(inputs),str(park):sha(park),str(Path(__file__)):sha(__file__)}
dataset=R/'.runtime/handeye_j3_external_evaluation_20261124_a01'
cached=[]
for f in dataset.glob('handeye_*.json'):
 row=read(f);assert row['q_deg'][2]<25
 for p,h in row['sources'].items():assert sha(p)==h
 cached.append(dict(station=row['station'],role='candidate_training_below25',group='board_20261124',q_rad=row['q_rad'],stamp_ns=row['stamp_ns'],T_camera_board=row['T_camera_board'],source_bindings=row['sources'],source_record=str(f)))
 raw_sources[str(f)]=sha(f)
source_dir=M/'handeye_j3_adaptive_20261124T043648048496Z'
plan_file=dataset/'FROZEN_PLAN.json';ep=read(plan_file)
assert sha(ep['evaluator'])==ep['evaluator_sha256']
spec=importlib.util.spec_from_file_location('frozen_external',ep['evaluator']);ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev)
b,_,_,_,anchor,fingerprint=ev.setup();refs=ep['references']
new=[]
for d in sorted(M.glob(source_dir.name+'_s*_j*')):
 if not (d/'terminal.json').exists():continue
 t=read(d/'terminal.json')
 if t['status']!='completed':continue
 gs=next(d.glob('*post_hold_geometry.json'));g=read(gs)
 assert np.degrees(g['accepted_positions_rad'][2])<25
 new.append((d,g))
assert len(new)==8
plan=dict(scope='Independent effective-kinematic hypothesis only; no firmware/SDK zero write, no URDF/config deployment.',
 input_roles='PARK30 fixed training; original heldout unchanged; additional completed rawJ3<25 candidates deduplicated by measured pose. Entire J3>=25 and all later movement withheld.',
 parameters=['X_tx_mm','X_ty_mm','X_tz_mm','X_rx_deg','X_ry_deg','X_rz_deg','effective_opposite23_deg','effective_J5_deg'],
 fixed_gauges='q1/q4/q6 offsets zero; model2 offset +delta, model3 -delta, model5 gamma; effective labels do not establish hardware zero errors.',
 objective='Original centered_residual, board-origin position in mm and SO3 in 0.1 degree; one current fixed board group, original FK/camera/board dimensions held fixed.',
 initial='Frozen PARK X, both effective offsets zero',solver='One original least_squares, 3-point Jacobian, no bounds, max_nfev150, xtol/ftol/gtol1e-10. Diagnostic only.',
 validation='All prior heldouts, rawJ3>=25 entire segment, historical board groups and original grasp failures remain external.',
 sources=raw_sources,scheduled_new_canonical=[str(d) for d,g in new],fit_calls=0,physical_commands=0)
save('FROZEN_PLAN.json',plan)
for d,g in new:
 row=ev.evaluate_station(d,b,metric,metric.MetricFk((d/'robot_description.urdf').read_text()),refs,anchor,fingerprint)
 save(d.name+'.json',row)
 cached.append(dict(station=row['station'],role='candidate_training_below25',group='board_20261124',q_rad=row['q_rad'],stamp_ns=row['stamp_ns'],T_camera_board=row['T_camera_board'],source_bindings=row['sources'],source_record=str(P/(d.name+'.json'))))
cached.sort(key=lambda r:r['stamp_ns']);excluded=[]
for r in cached:
 q=np.degrees(r['q_rad']);near=[x for x in train+held if np.max(np.abs(q-np.degrees(x['q_rad'])))<=.5]
 if near:excluded.append(dict(station=r['station'],reason='additional near existing train/heldout',near=near[0]['station']))
 else:r['role']='training';train.append(r)
urdf=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
assert sha(urdf)=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
fk=metric.MetricFk(urdf.read_text());X0=np.array(read(park)['X_tool_camera_link'])
rows=[dict(q=np.array(r['q_rad']),C=np.array(r['T_camera_board']),fk=fk,group='board_20261124') for r in train]
def expand(z):return np.r_[z[:6],z[6],-z[6],0.,z[7]]
fun=lambda z:metric.centered_residual(rows,X0,expand(z),.1)
audits=[]
for step in [.001,.003]:
 J=metric.central_jacobian(fun,np.zeros(8),step);u,s,v=np.linalg.svd(J,full_matrices=False);rank=int(sum(s>max(s[0]*1e-7,1e-6)))
 audits.append(dict(step=step,rank=rank,singular_values=s.tolist(),condition=float(s[0]/s[-1]),weakest_direction=v[-1].tolist(),noise_unit_sensitivity=np.sqrt(np.diag(np.linalg.pinv(J.T@J,rcond=1e-14))).tolist()))
manifest=dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),records=train,heldout=held,excluded=excluded,source_urdf=str(urdf),source_urdf_sha256=sha(urdf),initial_X=str(park),initial_X_sha256=sha(park),fit_calls=0)
save('TRAINING_MANIFEST.json',manifest);save('identifiability.json',dict(audits=audits,fit_calls=0,training_stations=len(train),original_heldout=len(held),excluded_additional=len(excluded)))
print('TRAINING',len(train),'HELDOUT',len(held),'EXCLUDED',len(excluded),'AUDIT',audits)
