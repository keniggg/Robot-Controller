"""Verify exact propagation of real production callback exception classes offline."""
import ast
from copy import deepcopy
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np

W=Path(sys.argv[1]);A=Path(sys.argv[2]);out=Path(sys.argv[3]);assert not out.exists()
sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
helper=W/'.runtime/contact_joint_placement_r18/r2/candidate/alicia_flexible_grasp/grasp/contact_joint_placement.py'
assert hashlib.sha256(helper.read_bytes()).hexdigest()=='f8a7ce40a8460269eaa5a788f170cdb4b46d621166114e8f23aa7b5d60930c8f'
spec=importlib.util.spec_from_file_location('alicia_flexible_grasp.grasp.contact_joint_placement',helper);m=importlib.util.module_from_spec(spec);sys.modules[spec.name]=m;spec.loader.exec_module(m)
from alicia_flexible_grasp.robot.observation_path_guard import FrozenObservationScene
from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry

def production_exception(path,name):
    raw=path.read_text();node=next(n for n in ast.parse(raw).body if isinstance(n,ast.ClassDef) and n.name==name)
    namespace={};exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])),str(path),'exec'),namespace)
    return namespace[name],hashlib.sha256(raw.encode()).hexdigest()

cancel,cancel_sha=production_exception(W/'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py','StreamResultCancelled')
contract,contract_sha=production_exception(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/remote_grasp6d_client.py','CandidateContractError')
rows=json.loads((A/'review_handoff/rejected_contact_evidence.json').read_text())['rows'];payload=rows[0]['payload'];failure=payload['precheck']
ref=failure['contact_failure_replay']['reference'];raw=gzip.decompress((Path(ref['store_root'])/ref['relative_path']).read_bytes());assert hashlib.sha256(raw).hexdigest()==ref['object_sha256'];d=json.loads(raw)
scene=FrozenObservationScene(**{k:np.array(v) if k in ['center','normal','rotation','size'] else v for k,v in d['scene'].items()});e=json.loads(d['plan_data']['contact_geometry_evidence']);goal=pose_matrix(d['plan_data']['poses_xyz_xyzw'][2])
geometry=dict(gripper=GripperGeometry(**d['config']['evaluated_gripper']),planned_T_base_tool0=goal,contact_center_base=e['contact_center_base'],contact_height_axis_base=e['contact_height_axis_base'],contact_height_bounds_m=e['contact_height_bounds_m'],minimum_contact_overlap_m=e['minimum_contact_overlap_m'],support_normal_base=scene.normal,support_offset_m=scene.offset,opening_width_m=.05)
base=dict(failure=failure,plan_id=d['binding']['plan_id'],source_stamp_ns=d['binding']['source_stamp_ns'],goal_pose=d['plan_data']['poses_xyz_xyzw'][2],support_normal_base=scene.normal,model_xml=d['model']['xml'],maximum_translation_m=.01825003812170441,scene=scene,contact_geometry=geometry,translation_evidence_limit_m=d['config']['grasp']['handeye_translation_max_error_m'])
results=[]
for kind,exception in [('StreamResultCancelled',cancel('request revoked')),('CandidateContractError',contract('MOVEIT_TIMEOUT','phase deadline consumed')),('ExternalTimeoutError',TimeoutError('external timeout')),('ExternalValueError',ValueError('external contract failure'))]:
    calls=[0]
    def callback():
        calls[0]+=1
        if calls[0]==2:raise exception
        return True
    try:
        proposal,audit=m.contact_joint_placement(**deepcopy(base),deadline_check=callback)
        row=dict(exception=kind,propagated=False,callback_calls=calls[0],proposal_returned=proposal is not None,audit=audit)
    except type(exception) as caught:row=dict(exception=kind,propagated=True,callback_calls=calls[0],same_exception_object=caught is exception)
    results.append(row)
assert all(r['propagated'] and r['callback_calls']==2 and r['same_exception_object'] for r in results)

# False and truthy non-bool returns are helper-owned outcomes, never exceptions.
local_results=[]
for value in [False, None, 1, np.bool_(True)]:
    calls=[0]
    def callback():
        calls[0]+=1
        return value if calls[0]==2 else True
    proposal,audit=m.contact_joint_placement(**deepcopy(base),deadline_check=callback)
    assert proposal is None and audit['fallback_allowed'] is False and calls[0]==2
    local_results.append(dict(return_value_type=type(value).__name__,return_value_repr=repr(value),audit=audit))

result=dict(schema=1,local_false_or_nonbool_results=local_results,helper_sha256=hashlib.sha256(helper.read_bytes()).hexdigest(),receipt_sha256=ref['object_sha256'],production_exception_source_sha256=dict(remote=cancel_sha,client=contract_sha),results=results,execution_authorized=False,hardware_operations=False)
out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n');print(json.dumps(result,sort_keys=True));print('OUTPUT_SHA256',hashlib.sha256(out.read_bytes()).hexdigest())
