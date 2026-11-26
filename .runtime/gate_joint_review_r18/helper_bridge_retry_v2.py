"""Independent complete helper/bridge/retry exception propagation with valid numeric evidence.

The plan is a constructed, rehashed fixture populated from the immutable f158
receipt, not the original historical ROS wire plan. Hardware guards and service
responses are injected, while geometry/scene construction, helper, bridge and
retry are production candidate functions. No motion or network is available.
"""
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
from copy import deepcopy
from dataclasses import replace
from unittest import mock
import numpy as np

W=Path(sys.argv[1]);A=Path(sys.argv[2]);out=Path(sys.argv[3])
assert not out.exists()
sys.path[:0]=[str(W/'src/alicia_flexible_grasp_supervisor/tests'),str(W/'src/alicia_flexible_grasp_supervisor/src'),str(W/'devel/lib/python3/dist-packages')]
from test_contact_height_window_proposals import fixture,remote
helper_path=W/'.runtime/contact_joint_placement_r18/r2/candidate/alicia_flexible_grasp/grasp/contact_joint_placement.py'
spec=importlib.util.spec_from_file_location('alicia_flexible_grasp.grasp.contact_joint_placement',helper_path)
helper_module=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=helper_module
spec.loader.exec_module(helper_module)
from alicia_flexible_grasp.grasp import contact_joint_placement as helper
from alicia_flexible_grasp.robot.observation_path_guard import FrozenObservationScene
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry

sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(remote.__file__)=='dc4c8f585abc0c43a5de407b35460929461df4afea5ce16b3ce7b2ddd0c95592'
assert sha(helper.__file__)=='f8a7ce40a8460269eaa5a788f170cdb4b46d621166114e8f23aa7b5d60930c8f'
payload=json.loads((A/'review_handoff/rejected_contact_evidence.json').read_text())['rows'][0]['payload']
source_failure=payload['precheck'];ref=source_failure['contact_failure_replay']['reference']
raw=gzip.decompress((Path(ref['store_root'])/ref['relative_path']).read_bytes())
assert hashlib.sha256(raw).hexdigest()==ref['object_sha256']
receipt=json.loads(raw);e=json.loads(receipt['plan_data']['contact_geometry_evidence'])
source_ns=receipt['binding']['source_stamp_ns']
source_stamp=remote.rospy.Time(source_ns//10**9,source_ns%10**9)
start=time.monotonic();cpu=time.process_time();rows=[]

def build():
    node,plan,prepared,runtime,good,bad,calls,clock,_=fixture()
    plan.valid=True
    plan.header.frame_id='base_link';plan.header.stamp=source_stamp
    plan.target_track_id=receipt['binding']['target_track_id']
    plan.poses=[remote.make_pose_stamped('base_link',p[:3],p[3:],stamp=source_stamp).pose
                for p in receipt['plan_data']['poses_xyz_xyzw']]
    geometry=plan.object_geometry
    geometry.valid=True;geometry.target_track_id=plan.target_track_id
    geometry.header.frame_id='base_link';geometry.header.stamp=source_stamp
    T=np.eye(4);T[:3,:3]=receipt['scene']['rotation'];T[:3,3]=receipt['scene']['center']
    geometry.pose_base=remote.make_pose_stamped('base_link',T[:3,3],
        remote.quaternion_from_matrix(T),stamp=source_stamp).pose
    for axis,size,normal in zip('xyz',receipt['scene']['size'],receipt['scene']['normal']):
        setattr(geometry.size_xyz_m,axis,size);setattr(geometry.support_normal_base,axis,normal)
    geometry.support_offset_m=receipt['scene']['offset']
    plan.refinement_translation_m=.00674996187829559
    plan.contact_geometry_evidence=receipt['plan_data']['contact_geometry_evidence']
    plan.required_open_width_m=e['required_open_width_m']
    plan.plan_id=remote.compute_plan_id(plan)
    scene=FrozenObservationScene.from_contact_plan(plan)
    np.testing.assert_allclose(scene.center,receipt['scene']['center'],rtol=0,atol=1e-15)
    np.testing.assert_allclose(scene.rotation,receipt['scene']['rotation'],rtol=0,atol=1e-14)
    np.testing.assert_allclose(scene.size,receipt['scene']['size'],rtol=0,atol=1e-15)
    node.gripper_geometry=GripperGeometry(**receipt['config']['evaluated_gripper'])
    node._contact_height_evidence_limit=lambda:receipt['config']['grasp']['handeye_translation_max_error_m']
    parameters=node._contact_height_recipe_parameters()
    frozen=remote.frozen_contact_geometry(plan,parameters['config'],parameters['opening'])
    np.testing.assert_allclose(frozen['planned_T_base_tool0'][:3,3],
        receipt['plan_data']['poses_xyz_xyzw'][2][:3],rtol=0,atol=1e-15)
    failure=deepcopy(source_failure)
    failure['plan_id']=plan.plan_id
    failure['contact_terminal_failure']['plan_id']=plan.plan_id
    bad=replace(bad,reason=failure['reason'])
    def strict(candidate,stages,current,state,operation,deadline_sec):
        calls.append((deepcopy(candidate),operation,deadline_sec))
        assert deadline_sec==123. and candidate.plan_id==plan.plan_id
        state['contact_sequence_precheck']=deepcopy(failure)
        state['validated_contact_precheck_failure']=deepcopy(failure)
        state['validated_contact_precheck_plan_id']=plan.plan_id
        return bad,{}
    node._final_contact_sequence_evaluation=strict
    node._contact_joint_window_proposal=remote.RemoteGrasp6DNode._contact_joint_window_proposal.__get__(node)
    node._contact_lateral_window_proposal=mock.Mock(side_effect=AssertionError('fallback must not run'))
    return node,plan,prepared,runtime,calls

for stage in [1,2,5]:
    for kind in ['StreamResultCancelled','CandidateContractError','TimeoutError','ValueError']:
        node,plan,prepared,runtime,calls=build();before=deepcopy(plan);count=[0]
        error=({'StreamResultCancelled':lambda:remote.StreamResultCancelled('revoked frozen owner'),
                'CandidateContractError':lambda:remote.CandidateContractError('MOVEIT_TIMEOUT','original phase consumed'),
                'TimeoutError':lambda:TimeoutError('external owner clock error'),
                'ValueError':lambda:ValueError('external owner contract error')}[kind])()
        def owner_check(_prepared,_deadline):
            count[0]+=1
            if count[0]==stage:raise error
        node._require_current_contact_precheck_phase=owner_check
        try:
            with mock.patch.object(remote.rospy,'get_param',return_value=receipt['model']['xml']):
                node._strict_check_final_near_field_plan(plan,prepared,runtime)
            raise AssertionError('exception swallowed')
        except type(error) as caught:
            frames=[];tb=caught.__traceback__
            while tb:
                frames.append(dict(function=tb.tb_frame.f_code.co_name,
                                   file=tb.tb_frame.f_code.co_filename,line=tb.tb_lineno))
                tb=tb.tb_next
            assert caught is error,(kind,stage,str(caught),runtime.get('contact_height_window_search'))
            names=[f['function'] for f in frames]
            for name in ['_strict_check_final_near_field_plan','_contact_height_window_retry',
                         '_contact_joint_window_proposal','contact_joint_placement','check',
                         'joint_deadline_check','owner_check']:
                assert name in names,(name,names)
            assert count[0]==stage
            assert plan==before and len(calls)==1
            assert runtime['contact_height_window_search']['proposals']==[]
            assert 'final_execution_sequence' not in runtime and 'final_strict_plan_id' not in runtime
            node._registered_sequence_geometry_gate.assert_not_called()
            node._contact_lateral_window_proposal.assert_not_called()
            rows.append(dict(kind=kind,callback_stage=stage,callback_calls=count[0],
                same_object=True,propagated=True,full_chain_frames=frames,
                plan_unchanged=True,no_new_admission_or_fallback=True,
                source_constructed_plan_id=plan.plan_id,original_deadline_sec=123.))
            print('PASS',kind,stage,flush=True)

result=dict(schema=1,hardware_operations=False,execution_authorized=False,
    exact_historical_plan_reconstructed=False,
    fixture_kind='constructed rehashed plan using immutable receipt numeric geometry and source; only two failure plan_id fields rebound to new hash',
    original_receipt_sha256=ref['object_sha256'],
    helper_sha256=sha(helper.__file__),integration_sha256=sha(remote.__file__),
    script_sha256=sha(__file__),rows=rows,
    resources=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),
                   elapsed_sec=time.monotonic()-start,cpu_sec=time.process_time()-cpu))
out.write_text(json.dumps(result,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+'\n')
print('OUTPUT_SHA256',sha(out),flush=True)

