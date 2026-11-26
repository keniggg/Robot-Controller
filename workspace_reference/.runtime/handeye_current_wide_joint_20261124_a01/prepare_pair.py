"""Prepare review-only model plus hand-eye bytes; verify equivalence without deployment."""
import os,sys,json,hashlib,importlib.util,re,math,difflib
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parent;R=P.parents[1];W=R/'.worktrees/protocol-v3-upgrade'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline artifact preparation only')
sys.addaudithook(offline)
cfile=P/'candidate_frozen.json';assert sha(cfile)=='70a195ab40b40386d463bd5ffa094988cd467dc8483384e432f7e366e5c6cbe7';c=json.loads(cfile.read_text())
original=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf';assert sha(original)==c['source_urdf_sha256'];src=original.read_text();out=src;changes=[]
matrix=lambda r:r.as_matrix() if hasattr(r,'as_matrix') else r.as_dcm()
for joint,delta in [(2,c['effective_offsets_deg'][1]),(3,c['effective_offsets_deg'][2]),(5,c['effective_offsets_deg'][4])]:
 pattern=r'(<joint\s+name="Joint%d"(?=\s|>).*?</joint>)'%joint;m=re.search(pattern,out,re.S);assert m
 fragment=m.group(1);origin=re.search(r'<origin\b[^>]*rpy="([^"]+)"[^>]*/>',fragment);assert origin
 rpy=np.array([float(x) for x in origin.group(1).split()]);newR=matrix(Rotation.from_euler('xyz',rpy))@matrix(Rotation.from_rotvec(np.array([0,0,math.radians(delta)])))
 rotation=(Rotation.from_matrix(newR) if hasattr(Rotation,'from_matrix') else Rotation.from_dcm(newR));newrpy=rotation.as_euler('xyz');value=' '.join(format(float(x),'.17g') for x in newrpy)
 neworigin=origin.group(0).replace('rpy="'+origin.group(1)+'"','rpy="'+value+'"');newfragment=fragment.replace(origin.group(0),neworigin);assert newfragment!=fragment
 out=out[:m.start()]+newfragment+out[m.end():];changes.append(dict(joint='Joint%d'%joint,effective_offset_deg=delta,old_origin=origin.group(0),new_origin=neworigin))
candidate=P/'review_only_pair';candidate.mkdir();newfile=candidate/'current_assembly_effective78.urdf'
with newfile.open('x') as f:f.write(out)
with (candidate/'model.patch').open('x') as f:f.write(''.join(difflib.unified_diff(src.splitlines(True),out.splitlines(True),fromfile=str(original),tofile=str(newfile))))
metricfile=W/'.runtime/audit_joint_metric_identifiability.py';s=importlib.util.spec_from_file_location('paired_fk_check',metricfile);metric=importlib.util.module_from_spec(s);s.loader.exec_module(metric);fk0=metric.MetricFk(src);fk1=metric.MetricFk(out);off=np.radians(c['effective_offsets_deg'])
plan=json.loads(Path(json.loads((P/'FROZEN_PLAN.json').read_text())['input_plan']).read_text());qq=[np.array(r['q_rad']) for r in plan['training']+plan['heldout']]
rng=np.random.RandomState(2481);qq+=[rng.uniform(-1.2,1.2,6) for _ in range(100)]
errors=[float(np.max(abs(fk0(q+off)-fk1(q)))) for q in qq];assert max(errors)<1e-12
X=np.array(c['X_tool_camera_link']);q=metric.from_matrix(X[:3,:3]).as_quat()
text='# REVIEW ONLY: paired effective-kinematic candidate; not deployed or formally qualified.\nparameters:\n  eye_on_hand: true\n  robot_base_frame: base_link\n  robot_effector_frame: tool0\n  tracking_base_frame: camera_link\n  tracking_marker_frame: charuco_auto_20260927T102700Z\ntransformation:\n'
for n,v in zip(['qx','qy','qz','qw','x','y','z'],list(q)+list(X[:3,3])):text+='  %s: %.17g\n'%(n,float(v))
eye=candidate/'current_assembly_effective78_eye_on_hand.yaml'
with eye.open('x') as f:f.write(text)
save(candidate/'artifact_check.json',dict(scope='Offline mathematical encoding equivalence only; not robot qualification or deployment approval',baseline_model=str(original),baseline_sha256=sha(original),candidate_sha256=sha(cfile),changes=changes,reference_q_count=len(qq),maximum_FK_element_difference=max(errors),sdk_commands_changed=False,firmware_zero_changes=False,physical_steps=0,physical_commands=0,formal_parameters_changed=False,files={str(p):sha(p) for p in [newfile,eye,candidate/'model.patch',Path(__file__)]},remaining='Runtime model identity/qualification binding remains original and would reject this new model; no bypass or deployment performed. Runtime restart/MoveIt/TF/model consistency require separate concrete review.'))
print('PAIR',sha(newfile),sha(eye),'equivalence',len(qq),max(errors))
