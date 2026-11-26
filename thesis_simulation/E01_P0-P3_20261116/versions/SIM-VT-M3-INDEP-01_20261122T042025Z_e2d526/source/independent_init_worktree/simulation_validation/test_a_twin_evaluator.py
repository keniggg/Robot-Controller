"""Contract tests only. No MuJoCo stepping or physical qualification here."""
from copy import deepcopy
from collections import deque
import io
import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from simulation_validation.a_twin_evaluator import (
    ADynamicTwinEvaluator, MeasuredTimings, PredictionStop, _Rollout, accepted_qualification,
    compensated_prediction_curve, qualification_checks, request_scene_xml, seal_qualification)
from simulation_validation.evidence import reference
from simulation_validation.twin_boundary import IsolatedTwinBoundary


def test_prediction_discards_every_original_target_field():
    xml = '''<mujoco><compiler meshdir="assets"/><option timestep="0.002" gravity="0 0 -9.81"/>
    <worldbody><body name="Link6"><inertial mass="0.12" diaginertia="1 2 3" pos="0 0 0"/>
    <geom type="mesh" mesh="A" friction="0.8 0.02 0.001"/></body>
    <body name="diagnostic_target" pos="9 8 7" quat="0 1 0 0"><inertial mass="99"/>
    <geom name="hidden_world_shape" type="sphere" size="9"/><freejoint name="diagnostic_target_free"/></body>
    <body name="detected_support" mocap="true"><geom type="plane" friction="1.2 0.08 0.02"/></body>
    </worldbody><actuator><position joint="Joint1" kp="90" kv="12"/></actuator></mujoco>'''
    payload = dict(object_model=dict(size_xyz_m=[.021,.017,.031], mass_kg=.02, friction=[.1,.005,.0001]))
    result = ET.fromstring(request_scene_xml(xml, payload))
    old = ET.fromstring(xml)
    target = result.find(".//body[@name='diagnostic_target']")
    assert target.attrib == dict(name='diagnostic_target', pos='0 0 0', quat='1 0 0 0')
    assert target.find('inertial') is None
    assert target.find('geom').get('type') == 'box'
    assert np.allclose([float(x) for x in target.find('geom').get('size').split()], [.0105,.0085,.0155])
    for selector in ('option', 'actuator', ".//body[@name='Link6']", ".//body[@name='detected_support']"):
        assert ET.tostring(result.find(selector)) == ET.tostring(old.find(selector))
    assert 'hidden_world_shape' not in ET.tostring(result, encoding='unicode')


def reports():
    positive = dict(binding={'bound':'mock contract only'}, original_gate=dict(ok=True),
        prediction_mj_step_calls=30, stages_completed=['lift_diagnostics_completed'],
        request=dict(sha256='same-request'), final_state_sha256='same-state',
        response=dict(simulation_ok=False, failure_code='MUJOCO_LIFT_FAILED'),
        wall_sec=1.,return_wall_sec=1.1,timeout_sec=40.,
        qpos_written_during_dynamic_steps=False)
    negative = deepcopy(positive)
    negative.update(original_gate=dict(ok=False), response=dict(simulation_ok=False, failure_code='MUJOCO_COLLISION'))
    return [positive, deepcopy(positive), negative]


@pytest.mark.parametrize('index,key,value', [
    (0,'prediction_mj_step_calls',0), (1,'final_state_sha256','different'),
    (1,'request',dict(sha256='changed-input')), (0,'stages_completed',[]),
    (2,'original_gate',dict(ok=True)), (2,'prediction_mj_step_calls',0),
    (2,'response',dict(failure_code='MUJOCO_PREDICTION_TIMEOUT')),
    (0,'qpos_written_during_dynamic_steps',True),
    (0,'return_wall_sec',40.1), (0,'wall_sec',float('inf')),
    (0,'diagnostic_lift_handoff',True),
])
def test_incomplete_or_failed_physical_claims_cannot_qualify(index,key,value):
    evidence = reports()
    evidence[index][key] = value
    assert qualification_checks(evidence)['qualified'] is False


def envelope(tmp_path, *, passed=True, command_module='simulation_validation.a_twin_evaluator'):
    files = {
        'qualification.json':dict(kind='a_dynamic_twin_qualification',qualified=True),
        'isolation_result.json':dict(passed=passed,returncode=0,source_changed=[],import_violations=[],
            boundary_attempts=[],source_manifest_sha256='frozen'),
        'command.json':dict(output=str(tmp_path),manifest_sha256='frozen',
            command=['python3','-m',command_module,'qualify']),
    }
    for name, value in files.items():
        (tmp_path/name).write_text(json.dumps(value))
    return dict(kind='a_dynamic_twin_acceptance',qualification=reference(tmp_path/'qualification.json'),
        isolation_result=reference(tmp_path/'isolation_result.json'), command=reference(tmp_path/'command.json'))


def test_inner_qualification_without_outer_audit_is_unavailable():
    with pytest.raises(ValueError,match='acceptance envelope'):
        accepted_qualification(dict(kind='a_dynamic_twin_qualification',qualified=True))


def test_failed_outer_audit_is_not_sealed(tmp_path):
    envelope(tmp_path,passed=False)
    with pytest.raises(ValueError,match='did not pass'):
        seal_qualification(tmp_path)
    assert not (tmp_path/'accepted_qualification.json').exists()


def test_wrong_outer_program_cannot_attest_predictions(tmp_path):
    proof=envelope(tmp_path,command_module='mock_pass_program')
    with pytest.raises(ValueError,match='finite qualification entry'):
        accepted_qualification(proof)


def test_changed_inner_proof_is_rejected(tmp_path):
    proof=envelope(tmp_path)
    (tmp_path/'qualification.json').write_text('{}')
    with pytest.raises(ValueError,match='source bytes changed'):
        accepted_qualification(proof)


def test_unqualified_evaluator_is_never_called_by_production_client(tmp_path,monkeypatch):
    from alicia_flexible_grasp.vision.mujoco_digital_twin_client import MujocoDigitalTwinClient
    evaluator=object.__new__(ADynamicTwinEvaluator)
    evaluator.qualified_for_gate=False
    evaluator.qualification_ref=None
    monkeypatch.setattr(ADynamicTwinEvaluator,'configuration',lambda self:dict(qualified_for_gate=False))
    def forbidden(*args,**kwargs):
        raise AssertionError('unqualified evaluator must not run')
    monkeypatch.setattr(ADynamicTwinEvaluator,'evaluate',forbidden)
    boundary=IsolatedTwinBoundary(tmp_path/'boundary',SimpleNamespace(now_ns=100),[],evaluator=evaluator)
    try:
        with pytest.raises(RuntimeError,match='UNIMPLEMENTED'):
            MujocoDigitalTwinClient('http://127.0.0.1:8002').simulate_grasp(dict(plan_id='mock'))
    finally:
        boundary.close()


def test_arbitrary_callback_cannot_supply_a_gate_pass(tmp_path):
    with pytest.raises(TypeError,match='only the isolated A'):
        IsolatedTwinBoundary(tmp_path/'fake',SimpleNamespace(now_ns=100),[],
            evaluator=SimpleNamespace(qualified_for_gate=True,qualification_ref={'path':'fake'}))


def test_timeout_and_shutdown_are_failures_before_any_motion():
    rollout=object.__new__(_Rollout)
    rollout.cancel_requested=lambda:True
    rollout.deadline=float('inf')
    rollout.d=SimpleNamespace(time=0.)
    with pytest.raises(PredictionStop,match='shutdown') as error:
        rollout.check_time()
    assert error.value.code=='MUJOCO_PREDICTION_CANCELLED'
    rollout.cancel_requested=None
    rollout.deadline=0.
    with pytest.raises(PredictionStop,match='wall budget') as error:
        rollout.check_time()
    assert error.value.code=='MUJOCO_PREDICTION_TIMEOUT'


def test_dynamic_state_writing_controller_is_stopped_before_mj_step():
    rollout=object.__new__(_Rollout)
    rollout.np=np
    rollout.d=SimpleNamespace(qpos=np.zeros(8),qvel=np.zeros(8),ctrl=np.zeros(8),time=0.)
    rollout.m=object()
    rollout.joints=rollout.actuators=list(range(8))
    rollout.check_time=lambda:None
    def overwrite(model,data,*args):data.qpos[0]=1.
    rollout.backend=SimpleNamespace(_command_arm_joint_positions=overwrite)
    with pytest.raises(PredictionStop,match='rewrote dynamic') as error:
        rollout.advance(np.zeros(8),'mock_contract')
    assert error.value.code=='A_TWIN_CONTROLLER_REWROTE_STATE'


def reference_checker(tmp_path, contacts):
    rollout=object.__new__(_Rollout)
    rollout.np=np
    rollout.d=SimpleNamespace(qpos=np.zeros(8))
    rollout.qadr=np.arange(8)
    rollout.m=object()
    rollout.output=tmp_path
    rollout.stages=[]
    rollout.check_time=lambda:None
    rollout.mj=SimpleNamespace(mj_forward=lambda *args:None)
    rollout.backend=SimpleNamespace(_copy_data=lambda m,d:deepcopy(d),_body_contacts=lambda m,d:contacts)
    def classify(values,*args,**kwargs):
        return SimpleNamespace(disallowed_collision=False,left_contact=bool(values),right_contact=False)
    rollout.engine=SimpleNamespace(TRAJECTORY_NAMES=('pregrasp','approach','grasp','lift'),
        _classify_close_contacts=classify)
    return rollout


def test_original_reference_gate_keeps_eighty_samples_off_dynamic_data(tmp_path):
    rollout=reference_checker(tmp_path,[])
    rollout.check_reference_path([np.full(6,i/10.) for i in range(1,5)])
    rows=json.loads((tmp_path/'kinematic_path_checks.json').read_text())
    assert len(rows['checks'])==80
    assert [sum(r['stage']==name for r in rows['checks']) for name in rollout.engine.TRAJECTORY_NAMES]==[20]*4
    assert np.array_equal(rollout.d.qpos,np.zeros(8))
    assert rows['real_mj_step_calls']==0


def test_original_reference_collision_rejects_before_physical_rollout(tmp_path):
    contact=SimpleNamespace(first_body='diagnostic_target',second_body='Link7',distance_m=-.001)
    rollout=reference_checker(tmp_path,[contact])
    with pytest.raises(PredictionStop,match='reference collision gate') as error:
        rollout.check_reference_path([np.ones(6)]*4)
    assert error.value.code=='MUJOCO_COLLISION'
    assert not rollout.stages
    assert np.array_equal(rollout.d.qpos,np.zeros(8))
    assert len(json.loads((tmp_path/'kinematic_path_checks.json').read_text())['checks'])==1


def test_exact_terminal_command_matches_source_spline_without_relaxing_range():
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients,_polynomial
    initial=np.array([0.]*6+[-.022499994704838083,.022499994704838083])
    final=initial.copy();final[-2:]=[-.025,.025]
    a=SimpleNamespace(positions=initial,velocities=[0.]*8,accelerations=[0.]*8)
    b=SimpleNamespace(positions=final,velocities=[0.]*8,accelerations=[0.]*8)
    # This is the actual recorded r39 arithmetic failure, not a new tolerance.
    polynomial_end=_polynomial(segment_coefficients(a,b,1.,8),1.)
    assert polynomial_end[-1]>.025 and polynomial_end[-2]<-.025
    rollout=object.__new__(_Rollout)
    rollout.np=np;rollout.targets=initial;rollout.stages=[]
    rollout.m=SimpleNamespace(opt=SimpleNamespace(timestep=.002))
    rollout.d=SimpleNamespace(time=0.)
    commands=[]
    rollout.advance=lambda targets,*args,**kwargs:commands.append(targets.copy())
    rollout.segment(final,1.,'mock_endpoint')
    assert len(commands)==500 and np.array_equal(commands[-1],final)
    assert all(-.025<=q[-2]<=0. and 0.<=q[-1]<=.025 for q in commands)


def test_genuine_requested_overshoot_still_rejects_before_step(tmp_path):
    rollout=object.__new__(_Rollout)
    rollout.np=np;rollout.output=tmp_path;rollout.steps=0
    rollout.d=SimpleNamespace(qpos=np.zeros(8),qvel=np.zeros(8),ctrl=np.zeros(8),time=0.)
    rollout.m=SimpleNamespace(actuator_ctrlrange=np.array([[-1.,1.]]*6+[[-.025,0.],[0.,.025]]))
    rollout.joints=rollout.actuators=list(range(8));rollout.check_time=lambda:None
    def command(model,data,joints,actuators,targets):data.ctrl[:]=targets
    rollout.backend=SimpleNamespace(_command_arm_joint_positions=command)
    target=np.zeros(8);target[-2]=-.025000001;target[-1]=.025
    with pytest.raises(PredictionStop,match='control target') as error:
        rollout.advance(target,'mock_real_overshoot')
    assert error.value.code=='A_TWIN_CONTROL_LIMIT' and rollout.steps==0
    receipt=json.loads((tmp_path/'control_rejection.json').read_text())
    assert receipt['requested_targets']==target.tolist()
    assert receipt['written_ctrl']==target.tolist()
    assert receipt['lower_excess'][-2]<0.
    assert receipt['rejected_before_mj_step'] and receipt['control_limits_relaxed'] is False


def test_qualification_readback_consumes_original_client_deadline(tmp_path,monkeypatch):
    from alicia_flexible_grasp.vision.mujoco_digital_twin_client import MujocoDigitalTwinClient
    from simulation_validation import twin_boundary as module
    evaluator=object.__new__(ADynamicTwinEvaluator)
    evaluator.qualified_for_gate=True
    proof=tmp_path/'mock_only_proof.json';proof.write_text('{}')
    evaluator.qualification_ref=reference(proof)
    monkeypatch.setattr(ADynamicTwinEvaluator,'configuration',lambda self:dict(mock_only=True))
    monkeypatch.setattr(ADynamicTwinEvaluator,'_validate_qualification',lambda self,proof:True)
    def forbidden(*args,**kwargs):raise AssertionError('expired proof budget must not start prediction')
    monkeypatch.setattr(ADynamicTwinEvaluator,'evaluate',forbidden)
    ticks=iter([1.,3.,3.])
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:next(ticks)))
    boundary=IsolatedTwinBoundary(tmp_path/'timed_boundary',SimpleNamespace(now_ns=100),[],evaluator=evaluator)
    try:
        with pytest.raises(TimeoutError,match='original client timeout'):
            MujocoDigitalTwinClient('http://127.0.0.1:8002',timeout_sec=1.).simulate_grasp(dict(plan_id='mock'))
    finally:
        boundary.close()
    receipt=json.loads((tmp_path/'timed_boundary/receipt_001.json').read_text())
    assert receipt['remaining_evaluation_budget_sec']<0.
    assert receipt['physical_simulation_performed'] is False


def test_late_positive_response_is_preserved_but_never_returned(tmp_path,monkeypatch):
    from alicia_flexible_grasp.vision.mujoco_digital_twin_client import MujocoDigitalTwinClient
    from simulation_validation import twin_boundary as module
    evaluator=object.__new__(ADynamicTwinEvaluator);evaluator.qualified_for_gate=True
    proof=tmp_path/'mock_only_proof.json';proof.write_text('{}')
    evaluator.qualification_ref=reference(proof)
    monkeypatch.setattr(ADynamicTwinEvaluator,'configuration',lambda self:dict(mock_only=True))
    monkeypatch.setattr(ADynamicTwinEvaluator,'_validate_qualification',lambda self,proof:True)
    monkeypatch.setattr(ADynamicTwinEvaluator,'evaluate',lambda *args,**kwargs:
        dict(simulation_ok=True,mock_only=True,a_prediction=dict(prediction_mj_step_calls=0)))
    ticks=iter([0.,.2,1.1,1.1])
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:next(ticks)))
    boundary=IsolatedTwinBoundary(tmp_path/'late',SimpleNamespace(now_ns=100),[],evaluator=evaluator)
    try:
        with pytest.raises(TimeoutError,match='response exceeded'):
            MujocoDigitalTwinClient('http://127.0.0.1:8002',timeout_sec=1.).simulate_grasp(dict(plan_id='mock'))
    finally:
        boundary.close()
    receipt=json.loads((tmp_path/'late/receipt_001.json').read_text())
    assert receipt['response_within_client_deadline'] is False
    assert receipt['error']['type']=='TimeoutError'
    assert json.loads((tmp_path/'late/response_001.json').read_text())['mock_only'] is True


class ArithmeticFk:
    """Simple test transform; no robot/physical success claim."""
    names=tuple('Joint%d'%i for i in range(1,7))
    model_sha256='a'*64
    limits=np.array([[-1.,1.]]*6)
    def __call__(self,q):
        matrix=np.eye(4);matrix[:3,3]=q[:3]
        return matrix


def compensation_case(bias=.01232068988006807):
    fk=ArithmeticFk()
    actual=np.array([-.2,-.41524496912196396,.3,.04,-.02,.1])
    hold=actual+np.array([.002,bias,.005,.0003,.0004,-.00001])
    positions=np.array([actual,actual+[.00001]*6,actual+[.00002]*6])
    sample=dict(model_sha256=fk.model_sha256,joint_names=list(fk.names),
        accepted_positions_rad=actual.tolist(),sdk_positions_rad=hold.tolist())
    goal=dict(position_m=positions[-1,:3].tolist(),quaternion_xyzw=[0.,0.,0.,1.])
    return fk,positions,sample,goal


@pytest.mark.parametrize('bias',[0.,.005,.01232068988006807])
def test_source_whole_curve_offset_keeps_hold_timing_goal_and_differences(bias,monkeypatch):
    from alicia_flexible_grasp.robot import contact_linear_compensation as source
    original=source.following_offset;calls=[]
    def observed(*args,**kwargs):
        calls.append(deepcopy(args));return original(*args,**kwargs)
    monkeypatch.setattr(source,'following_offset',observed)
    fk,positions,sample,goal=compensation_case(bias)
    nominal,shifted,audit=compensated_prediction_curve(positions,.002,fk,sample,goal)
    commands=np.array([p.positions for p in shifted.joint_trajectory.points])
    assert len(calls)==1
    assert np.array_equal(commands[0],sample['sdk_positions_rad'])
    assert np.allclose(np.diff(commands,axis=0),np.diff(positions,axis=0),rtol=0,atol=1e-16)
    assert np.array_equal([p.positions for p in nominal.joint_trajectory.points],positions)
    assert [p.time_from_start.to_nsec() for p in shifted.joint_trajectory.points]==[0,2000000,4000000]
    assert all(p.velocities==[] and p.accelerations==[] for p in shifted.joint_trajectory.points)
    assert audit['fixed_goal_pose']==goal['position_m']+goal['quaternion_xyzw']
    assert audit['authenticated_mapped_execution'] is False and audit['gate_qualification_eligible'] is False


def test_source_offset_bound_and_shifted_joint_limit_still_reject():
    fk,positions,sample,goal=compensation_case(.035001)
    with pytest.raises(ValueError,match='FOLLOWING_OUTSIDE_CONTRACT'):
        compensated_prediction_curve(positions,.002,fk,sample,goal)
    fk,positions,sample,goal=compensation_case()
    fk.limits=np.array([[-1.,1.]]*6);fk.limits[1,1]=-.41
    with pytest.raises(ValueError,match='COMPENSATED_JOINT_LIMIT'):
        compensated_prediction_curve(positions,.002,fk,sample,goal)


def stationary_prediction():
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    names=ArithmeticFk.names
    joints=''.join('<joint name="Joint%d" type="revolute"><parent link="l%d"/><child link="l%d"/>'
        '<axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>'%(i,i-1,i) for i in range(1,7))
    fk=SerialUrdfFk('<robot>'+joints+'</robot>',names,base='l0',tool='l6')
    rollout=object.__new__(_Rollout);rollout.np=np
    rollout.owner=SimpleNamespace(fk=fk,arm_names=names)
    q=np.array([.1]*6+[-.02,.02]);ctrl=q.copy();ctrl[1]+=.012
    rollout.reference_history=deque(dict(step=i,simulation_time_ns=i*2000000,qpos=q.copy(),ctrl=ctrl.copy())
        for i in range(1,152))
    rollout.d=SimpleNamespace(qpos=q.copy(),ctrl=ctrl.copy())
    rollout.qadr=rollout.actuators=np.arange(8)
    return rollout


def test_stable_capture_uses_complete_actual_prediction_window():
    rollout=stationary_prediction()
    sample=rollout.capture_stable_prediction_reference()
    assert sample['source_step']==151 and sample['accepted_sample_count']==151
    assert sample['sdk_positions_rad']==rollout.d.ctrl[:6].tolist()
    assert sample['accepted_positions_rad']==rollout.d.qpos[:6].tolist()
    assert sample['authenticated_sdk_or_driver_epoch'] is False


def test_contact_diagnostic_cannot_enter_without_ineligible_lift_mode(tmp_path):
    owner=object.__new__(ADynamicTwinEvaluator)
    with pytest.raises(ValueError,match='ineligible diagnostic lift'):
        owner.evaluate({},now_sec=1.,timeout_sec=40.,output=tmp_path/'never_created',
            diagnostic_contact_handoff=True)
    assert not (tmp_path/'never_created').exists()


@pytest.mark.parametrize('moving',[False,True])
def test_original_stationary_sampler_waits_for_real_new_samples_or_rejects(tmp_path,moving):
    """Mock transport contract only: not physics or task acceptance."""
    from simulation_validation.prediction_feedback import wait_stationary_prediction
    rollout=stationary_prediction();rollout.output=tmp_path
    rollout.d.time=.302;rollout.steps=151;rollout.m=SimpleNamespace(opt=SimpleNamespace(timestep=.002))
    rollout.targets=rollout.d.ctrl.copy();rollout.check_time=lambda:None
    def advance(targets,phase):
        rollout.steps+=1;rollout.d.time=rollout.steps*.002
        if moving:rollout.d.qpos[0]+=.0001
        rollout.reference_history.append(dict(step=rollout.steps,simulation_time_ns=rollout.steps*2000000,
            qpos=rollout.d.qpos.copy(),ctrl=rollout.d.ctrl.copy()))
    rollout.advance=advance
    if moving:
        with pytest.raises(Exception,match='horizon exceeded|FEEDBACK_UNAVAILABLE'):
            wait_stationary_prediction(rollout,'grasp')
    else:
        sample=wait_stationary_prediction(rollout,'grasp')
        assert sample['stationary_window_start_ns']>302000001
        assert sample['original_bounded_sampler']['original_function_code_reused'] is True
        assert rollout.steps>301
    assert (tmp_path/'grasp_stationary_sampling.json').is_file()


@pytest.mark.parametrize('fault',['short','moving_ctrl','drift'])
def test_unstable_or_incomplete_capture_rejects_without_added_wait(fault):
    rollout=stationary_prediction()
    if fault=='short':rollout.reference_history.popleft()
    elif fault=='moving_ctrl':rollout.reference_history[0]['ctrl'][0]+=.00001
    else:rollout.reference_history[0]['qpos'][0]+=.002
    with pytest.raises(PredictionStop) as error:
        rollout.capture_stable_prediction_reference()
    assert error.value.code=='A_TWIN_STATIONARY_REFERENCE_REJECTED'


@pytest.mark.parametrize('contact_stage',[False,True])
def test_raw_command_collision_checked_separately_without_touching_dynamic_state(tmp_path,contact_stage):
    rollout=object.__new__(_Rollout);rollout.np=np;rollout.output=tmp_path
    rollout.d=SimpleNamespace(qpos=np.zeros(8),qvel=np.zeros(8),ctrl=np.zeros(8))
    rollout.joints=rollout.actuators=list(range(8));rollout.qadr=np.arange(8)
    rollout.m=SimpleNamespace(jnt_range=np.array([[-1.,1.]]*8),actuator_ctrlrange=np.array([[-1.,1.]]*8))
    contact=SimpleNamespace(first_body='Link6',second_body='diagnostic_target',distance_m=-.001)
    rollout.backend=SimpleNamespace(_copy_data=lambda m,d:deepcopy(d),
        _body_contacts=lambda m,d:[contact] if d.qpos[0]>.005 else [])
    rollout.mj=SimpleNamespace(mj_forward=lambda *args:None)
    rollout.engine=SimpleNamespace(_slerp_rotation_matrix=lambda *args:np.eye(3),
        _orientation_error=lambda *args:np.zeros(3),CARTESIAN_LIFT_POSITION_TOLERANCE_M=.0002,
        CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD=.005,
        _classify_close_contacts=lambda contacts,*args,**kwargs:SimpleNamespace(disallowed_collision=bool(contacts)))
    rollout.tool=lambda d:np.eye(4);rollout.check_time=lambda:None
    rollout.timings=MeasuredTimings();rollout.lift_reference_evidence={}
    commands=np.zeros((2,6));commands[:,0]=.01
    proof_container={}
    kwargs=dict(stage='approach',evidence=proof_container,allow_finger=False) if contact_stage else {}
    if contact_stage:
        rollout.engine._classify_close_contacts=lambda contacts,*a,**k:SimpleNamespace(
            disallowed_collision=False,left_contact=bool(contacts),right_contact=False)
    with pytest.raises(PredictionStop) as error:
        rollout.check_lift_reference_paths([0.,1.],np.zeros((2,6)),commands,np.eye(4),np.zeros(3),np.eye(3),**kwargs)
    assert error.value.code=='MUJOCO_COLLISION'
    proof=(proof_container if contact_stage else rollout.lift_reference_evidence)['path_checks']
    assert proof['failure']['domain']=='raw_command' and proof['samples']==3
    assert all(np.array_equal(getattr(rollout.d,k),np.zeros(8)) for k in ('qpos','qvel','ctrl'))


def test_diagnostic_controller_can_never_qualify_even_with_positive_mock_results():
    fixture=reports()
    assert qualification_checks(fixture)['qualified'] is True
    for row in fixture:row['diagnostic_lift_handoff']=True
    checks=qualification_checks(fixture)
    assert checks['qualified'] is False and checks['checks']['controller_scope_eligible'] is False


def test_timing_percentiles_are_measured_and_wait_remains_unknown():
    timings=MeasuredTimings()
    for value in [1000000,2000000,3000000]:timings.add('controller',value)
    result=timings.report(np)
    assert result['categories']['controller']['total_sec']==.006
    assert result['categories']['controller']['p50_sec']==.002
    assert result['categories']['controller']['p95_sec']==pytest.approx(.0029)
    assert result['wait_wall_sec'] is None


def test_reused_timing_spans_record_nested_and_exception_exit(monkeypatch):
    from simulation_validation import a_twin_evaluator as module
    ticks=iter([1,4,8,13,17,21])
    monkeypatch.setattr(module.time,'perf_counter_ns',lambda:next(ticks))
    timings=MeasuredTimings()
    with timings.measure('controller'):
        with timings.measure('controller'):pass
    with pytest.raises(ValueError,match='rejected'):
        with timings.measure('controller'):raise ValueError('rejected')
    assert timings.samples['controller']==[4,12,4]
    assert timings.spans['controller'].starts==[]


def test_state_callback_receives_detached_prediction_only_value_and_costs_budget():
    rollout=object.__new__(_Rollout);rollout.timings=MeasuredTimings()
    rollout.diagnostic_lift_handoff=True
    original=dict(step=1,qpos=[.1],ctrl=[.2]);observed=[];checks=[]
    def observe(value):
        observed.append(value);value['qpos'][0]=99.
    rollout.on_state=observe;rollout.check_time=lambda:checks.append('same deadline')
    rollout.emit_state(json.dumps(original))
    assert original['qpos']==[.1]
    assert observed[0]['prediction_only'] is True and observed[0]['full_task_success'] is None
    assert checks==['same deadline'] and len(rollout.timings.samples['on_state_callback'])==1


def test_state_observer_failure_or_late_return_cannot_be_a_pass():
    rollout=object.__new__(_Rollout);rollout.timings=MeasuredTimings()
    rollout.diagnostic_lift_handoff=True
    def failed(value):raise ValueError('observer unavailable')
    rollout.on_state=failed;rollout.check_time=lambda:None
    with pytest.raises(PredictionStop) as failure:rollout.emit_state('{}')
    assert failure.value.code=='A_TWIN_STATE_OBSERVER_FAILED'
    rollout.on_state=lambda value:None
    def expired():raise PredictionStop('MUJOCO_PREDICTION_TIMEOUT','original budget')
    rollout.check_time=expired
    with pytest.raises(PredictionStop) as failure:rollout.emit_state('{}')
    assert failure.value.code=='MUJOCO_PREDICTION_TIMEOUT'


def constraint_measurement_fixture():
    """Array-only fixture, no MuJoCo engine or physical success evidence."""
    rollout=object.__new__(_Rollout);rollout.np=np;rollout.steps=22864;rollout.phase='approach'
    rollout.mimic_eq_id=3
    rollout.qadr=np.array([0,1,2,3,4,5,7,8])
    rollout.dofs=np.array([0,2,4,6,8,10,11,12])
    rollout.joints=list(range(8));rollout.actuators=[1,0,2,3,4,5,6,7]
    rollout.mj=SimpleNamespace(mjtConstraint=SimpleNamespace(mjCNSTR_EQUALITY=0))
    rollout.d=SimpleNamespace(time=45.728,qpos=np.arange(15,dtype=float)/1000,
        qvel=np.arange(14,dtype=float)/100,ctrl=np.arange(8,dtype=float)/10,
        qfrc_bias=np.arange(14,dtype=float),qfrc_constraint=-np.arange(14,dtype=float),
        qfrc_actuator=np.arange(14,dtype=float)*2,qfrc_passive=np.zeros(14),
        qacc=np.arange(14,dtype=float)*3,nefc=4,eq_active=np.array([1,0,1,1]),
        efc_id=np.array([3,3,2,3]),efc_type=np.array([0,1,0,0]),
        efc_pos=np.array([.000502,9.,8.,.000001]),efc_force=np.array([-.1,7.,6.,-.2]),
        efc_aref=np.array([-.3,4.,5.,-.6]))
    rollout.timings=MeasuredTimings();rollout.constraint_trace=io.StringIO();rollout.constraint_rows=0
    return rollout


def test_constraint_capture_uses_joint_dof_mapping_and_only_matching_equality_rows():
    rollout=constraint_measurement_fixture()
    before={name:getattr(rollout.d,name).copy() for name in ('qpos','qvel','ctrl','qfrc_constraint','efc_force')}
    row=rollout.constraint_diagnostics()
    assert row['joint_dof_fields']['qfrc_bias']==[0.,2.,4.,6.,8.,10.,11.,12.]
    assert row['qpos']==rollout.d.qpos[rollout.qadr].tolist()
    assert row['ctrl']==rollout.d.ctrl[rollout.actuators].tolist()
    assert [item['row_index'] for item in row['equality_rows']]==[0,3]
    assert row['equality_rows'][0]['efc_pos']==.000502
    assert row['equality_rows'][0]['efc_aref']==-.3
    assert row['equality_rows'][0]['efc_D'] is None and 'efc_D' in row['missing_efc_fields']
    assert row['additional_forward_or_step_calls']==0
    assert all(np.array_equal(getattr(rollout.d,name),value) for name,value in before.items())


def test_constraint_logging_is_step_aligned_and_separately_timed():
    rollout=constraint_measurement_fixture()
    rollout.record_constraint_diagnostics()
    row=json.loads(rollout.constraint_trace.getvalue())
    assert (row['step'],row['simulation_time_sec'],row['phase'])==(22864,45.728,'approach')
    assert rollout.constraint_rows==1
    assert all(len(rollout.timings.samples[name])==1 for name in
        ('constraint_diagnostic_capture','constraint_diagnostic_serialization','constraint_diagnostic_record_io'))


def test_constraint_model_snapshot_preserves_exact_fields_and_marks_missing_unknown():
    rollout=constraint_measurement_fixture()
    rollout.owner=SimpleNamespace(arm_names=ArithmeticFk.names)
    rollout.model_ref=dict(path='/mock/model.xml',sha256='a'*64)
    rollout.m=SimpleNamespace(jnt_bodyid=np.arange(8),jnt_axis=np.tile([0.,0.,1.],(8,1)),
        body_mass=np.arange(8,dtype=float),body_inertia=np.ones((8,3)),qpos0=np.zeros(15),
        eq_data=np.tile([0.,-1.,0.,0.,0.],(4,1)),eq_active0=np.ones(4),
        eq_solref=np.tile([.02,1.],(4,1)),eq_solimp=np.tile([.9,.95,.001,.5,2.],(4,1)),
        opt=SimpleNamespace(timestep=.002,integrator=3))
    before=rollout.m.eq_data.copy()
    snapshot=rollout.constraint_model_snapshot()
    assert snapshot['mimic_equality']['fields']['eq_data']==[0.,-1.,0.,0.,0.]
    assert snapshot['mimic_equality']['fields']['eq_solref']==[.02,1.]
    assert snapshot['mimic_equality']['fields']['eq_type'] is None
    assert snapshot['joint_fields']['jnt_axis']==[[0.,0.,1.]]*8
    assert snapshot['physical_parameters_modified'] is False
    assert np.array_equal(rollout.m.eq_data,before)
