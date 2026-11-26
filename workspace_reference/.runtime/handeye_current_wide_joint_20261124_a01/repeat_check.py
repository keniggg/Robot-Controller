"""Read sealed exact-reference return. Does not create a physical sampling result."""
import os,json,hashlib,importlib.util,math
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
P=Path(__file__).resolve().parent;R=P.parents[1];W=R/'.worktrees/protocol-v3-upgrade';M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');O=M/'handeye_return_repeat_20261124T051516896685Z'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
end=read(O/'END.json');assert end.get('target_reached') is True
last=Path(end['previous']);term=read(last/'terminal.json');assert term['status']=='completed' and term['commands_published']==1
start=M/'handeye_j3_adaptive_20261124T041909423099Z_s17_j5'
words=lambda q:[int(math.floor((float(v)+math.pi)/(2*math.pi/4096)+.5)) for v in q[:6]]
assert words(np.radians(read(start/'proposal.json')['target_deg']))==words(np.radians(read(last/'proposal.json')['target_deg']))
a=read(R/'.runtime/handeye_j3_external_evaluation_20261124_a01'/ (start.name+'.json'));b=read(P/'external_return'/(last.name+'.json'))
for r in [a,b]:
 for p,h in r['sources'].items():assert sha(p)==h,p
mf=W/'.runtime/audit_joint_metric_identifiability.py';s=importlib.util.spec_from_file_location('repeat_metric',mf);metric=importlib.util.module_from_spec(s);s.loader.exec_module(metric)
model=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf';eye=model.parent/'d405_expanded_metric_candidate_eye_on_hand.yaml';fk=metric.MetricFk(model.read_text());X0=metric.handeye(eye)[0]
helper=R/'.runtime/handeye_diagnostic_current_mount_20261124_a02/frozen_math_helpers.py'
# Board centre dimensions are the same recorded board geometry, no new detector run.
centre=np.array([.09,.0675,0.,1.]);q0=np.array(a['q_rad']);q1=np.array(b['q_rad']);C0=np.array(a['T_camera_board']);C1=np.array(b['T_camera_board']);pair=read(P/'candidate_frozen.json');rigid=read(R/'.runtime/handeye_current_wide_rigid_20261124_a01/candidate_frozen.json')
dd={}
for name,X,o in [('deployed',X0,np.zeros(6)),('new_rigid78',np.array(rigid['X_tool_camera_link']),np.zeros(6)),('paired_effective78',np.array(pair['X_tool_camera_link']),np.radians(pair['effective_offsets_deg']))]:
 A=fk(q0+o)@X@C0;B=fk(q1+o)@X@C1
 dd[name]=dict(board_origin_repeat_mm=float(np.linalg.norm(A[:3,3]-B[:3,3])*1000),board_centre_repeat_mm=float(np.linalg.norm((A@centre-B@centre)[:3])*1000),board_rotation_repeat_deg=float(np.linalg.norm(metric.from_matrix(A[:3,:3].T@B[:3,:3]).as_rotvec())*180/np.pi))
observed=C1@np.linalg.inv(C0)
out=dict(scope='One original SDK reference after a 29-step large-view return. Not a global mechanical backlash measurement.',completed_return_steps=end['completed_steps'],first=str(start),returned=str(last),first_stamp_ns=a['stamp_ns'],returned_stamp_ns=b['stamp_ns'],same_SDK_reference=True,raw_q_delta_deg=np.degrees(q1-q0).tolist(),image_derived_camera_translation_mm=float(np.linalg.norm(observed[:3,3])*1000),image_derived_camera_rotation_deg=float(np.linalg.norm(metric.from_matrix(observed[:3,:3]).as_rotvec())*180/np.pi),scores=dd,sources={str(p):sha(p) for p in [O/'END.json',start/'proposal.json',last/'proposal.json',model,eye,mf,P/'candidate_frozen.json']},physical_commands=0,fit_calls=0)
with (P/'repeat_check.json').open('x') as f:json.dump(out,f,indent=2,ensure_ascii=False)
print(json.dumps(out),flush=True)
