"""Offline original configuration resolver and diagnostic model rejection boundary."""
import ast,json,hashlib,os,sys,types,importlib.util
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parent;R=P.parents[1];W=R/'.worktrees/protocol-v3-upgrade';D=P/'review_only_pair'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def offline(e,a):
 if e in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline only')
sys.addaudithook(offline)
source=W/'src/alicia_flexible_grasp_supervisor/scripts/handeye_transform_node.py';tree=ast.parse(source.read_text());node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='resolve_transform_config')
ns={'os':os,'yaml':yaml};exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),ns)
eye=D/'current_assembly_effective78_eye_on_hand.yaml';resolved=ns['resolve_transform_config']({'calibration_file':str(eye),'parent_frame':'tool0','child_frame':'camera_link'});assert resolved['source']==str(eye) and resolved['parent_frame']=='tool0' and resolved['child_frame']=='camera_link'
r=Rotation.from_quat(resolved['rotation_xyzw']);mat=r.as_matrix() if hasattr(r,'as_matrix') else r.as_dcm();X=np.eye(4);X[:3,:3]=mat;X[:3,3]=resolved['translation_xyz'];expected=np.array(json.loads((P/'candidate_frozen.json').read_text())['X_tool_camera_link']);np.testing.assert_allclose(X,expected,atol=1e-12,rtol=0)
# The actual candidate guard is not loosened for the new model.
guard_source=R/'.runtime/handeye_sampling3_candidate_20261124_a01/wider_board_step.py';g=ast.parse(guard_source.read_text());method=next(n for n in g.body if isinstance(n,ast.ClassDef) and n.name=='Probe').body[0];assert method.name=='check_model_identity'
oldmodel=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf';newmodel=D/'current_assembly_effective78.urdf';oldsha=sha(oldmodel);newsha=sha(newmodel)
ns={'base':types.SimpleNamespace(rospy=types.SimpleNamespace(get_param=lambda key:newmodel.read_text())),'hashlib':hashlib,'active_sha':oldsha}
exec(compile(ast.Module(body=[method],type_ignores=[]),str(guard_source),'exec'),ns)
reason=None
try:ns['check_model_identity'](types.SimpleNamespace(fk=types.SimpleNamespace(model_sha256=newsha),archived_urdf_sha256=newsha))
except RuntimeError as e:reason=str(e)
assert reason=='FK/archived/current model is not the verified Gen36 pair'
result=dict(scope='Offline selected pure-function load and negative guard only. Not runtime ROS import, qualification or deployment.',resolver=dict(source=str(source),sha256=sha(source),lines=[node.lineno,node.end_lineno],resolved=resolved,matrix_max_abs_error=float(np.max(abs(X-expected)))),model_guard=dict(source=str(guard_source),sha256=sha(guard_source),original_active_sha256=oldsha,new_model_sha256=newsha,original_check_still_rejects_unqualified_new_model=True,reason=reason),physical_commands=0,ros_nodes_started=0,parameters_changed=False)
with (D/'loader_check.json').open('x') as f:json.dump(result,f,indent=2,ensure_ascii=False)
print('PASS original resolver matrix; PASS unchanged guard rejects unqualified model; zero physical commands')
