"""Constructed protocol checks, never physical qualification or task trials."""
from copy import deepcopy
import json
import gzip
from pathlib import Path
import pytest

from simulation_validation.closure_phase import (
    KIND,SCOPE,REQUIRED_STAGES,acceptance_envelope,current_limits,
    loaded_opposed_contact,robot_signature,validate_phase_response,trace_identity)
from simulation_validation.evidence import reference
from simulation_validation.closure_horizon import POLICY, derive

BINDING={'constructed':'no authority','simulation_horizon_policy':POLICY}


def response():
    contacts=[dict(finger=side,position_base_m=[x,0.,0.],normal_base=[-sign,0.,0.],
                   normal_force_n=.2) for side,x,sign in [('left',-.01,-1),('right',.01,1)]]
    state=dict(object_position_m=[0.,0.,0.],classification=dict(two_sided=True,disallowed_collision=False),
        gripper=dict(measured_inner_gap_m=.02,jaw_axis_base=[1.,0.,0.],
            left_object_normal_force_n=.2,right_object_normal_force_n=.2,finger_object_contacts=contacts))
    return dict(kind=KIND,evaluation_scope=SCOPE,binding=dict(BINDING),plan_id='test',
        candidate_source='tabletop_geometry',candidate_source_lineage=['tabletop_geometry'],
        hardware_connected=False,original_full_protocol_response=False,lift_tested=False,lift_success=None,
        full_task_success=None,phase_ok=True,failure_code='',failure_reason='',wall_sec=1.,timeout_sec=40.,
        physics=dict(qpos_written_during_dynamic_steps=False,prediction_mj_step_calls=1000,
            simulation_time_sec=2.,stages_completed=list(REQUIRED_STAGES),
            simulation_horizon=derive(.002,[.1]*4,400)),
        ik_results=[dict(name=n,success=True,position_error_m=.00019,orientation_error=.0049)
            for n in ('pregrasp','approach','grasp','lift')],
        close_evidence=dict(requested_phase_samples=400,preparation_samples=400,close_samples=400,
            close_final_state=state))


def validate(r):
    return validate_phase_response(r,'test',binding=BINDING,
        candidate_source='tabletop_geometry',candidate_source_lineage=['tabletop_geometry'])


def test_separate_protocol_has_no_production_success_or_score_authority():
    r=response();v=validate(r)
    assert v.ok and v.score==0.
    from alicia_flexible_grasp.vision.mujoco_digital_twin_client import validate_mujoco_gate_response
    assert not validate_mujoco_gate_response(r,'test',80.,require_lift_success=False).ok


@pytest.mark.parametrize('key,value',[
    ('kind','production'),('evaluation_scope','lift'),('binding',{}),('plan_id','other'),
    ('hardware_connected',True),('original_full_protocol_response',True),('lift_tested',True),
    ('lift_success',True),('full_task_success',True),('candidate_source','not_supported'),
    ('candidate_source_lineage',['graspnet']),('phase_ok',1),('failure_code','MUJOCO_COLLISION'),
    ('wall_sec',40.1),('wall_sec',float('nan')),('timeout_sec',float('inf'))])
def test_identity_provenance_scope_and_deadline_changes_reject(key,value):
    r=response();r[key]=value;assert not validate(r).ok


@pytest.mark.parametrize('field,value',[
    ('position_error_m',.00020001),('position_error_m',.001),
    ('orientation_error',.005001),('orientation_error',.1),('success',False)])
def test_original_strict_ik_limits_not_relaxed(field,value):
    r=response();r['ik_results'][0][field]=value;assert not validate(r).ok
    assert current_limits()['CARTESIAN_LIFT_POSITION_TOLERANCE_M']==.0002
    assert current_limits()['CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD']==.005


@pytest.mark.parametrize('failure',['one_side','unloaded','same_side_of_object','unaligned',
    'same_normal','invalid_gap','collision','invalid_axis','missing_step','missing_stage','incomplete_close'])
def test_loaded_closure_requires_geometry_load_and_complete_physics(failure):
    r=response();s=r['close_evidence']['close_final_state'];g=s['gripper'];cts=g['finger_object_contacts']
    if failure=='one_side':cts.pop()
    elif failure=='unloaded':g['left_object_normal_force_n']=0.
    elif failure=='same_side_of_object':s['object_position_m']=[-.1,0.,0.]
    elif failure=='unaligned':cts[0]['normal_base']=[0.,1.,0.]
    elif failure=='same_normal':cts[0]['normal_base']=cts[1]['normal_base'][:]
    elif failure=='invalid_gap':g['measured_inner_gap_m']=.05001
    elif failure=='collision':s['classification']['disallowed_collision']=True
    elif failure=='invalid_axis':g['jaw_axis_base']=[0.,0.,0.]
    elif failure=='missing_step':r['physics']['prediction_mj_step_calls']=0
    elif failure=='missing_stage':r['physics']['stages_completed'].remove('approach')
    elif failure=='incomplete_close':r['close_evidence']['close_samples']=399
    assert not validate(r).ok


@pytest.mark.parametrize('gap,axis',[(.006,[1.,0.,0.]),(.039,[0.,1.,0.]),(.025,[0.,0.,-1.])])
def test_contact_contract_varies_width_pose_and_location(gap,axis):
    r=response();s=r['close_evidence']['close_final_state'];g=s['gripper'];center=[.4,-.3,.1]
    s['object_position_m']=center;g['measured_inner_gap_m']=gap;g['jaw_axis_base']=axis
    for sign,ct in zip((-1,1),g['finger_object_contacts']):
        ct['position_base_m']=[c+sign*gap/2*a for c,a in zip(center,axis)]
        ct['normal_base']=[-sign*a for a in axis]
    assert validate(r).ok


def test_robot_signature_ignores_only_unknown_target_and_preserves_physics(tmp_path):
    xml='<mujoco><option timestep="0.002"/><worldbody><body name="robot"><geom size="1"/></body><body name="diagnostic_target"><geom size=".02"/></body></worldbody></mujoco>'
    p=tmp_path/'model.xml';p.write_text(xml);first=robot_signature(tmp_path,{'a':'hash'})
    p.write_text(xml.replace('size=".02"','size=".03"'))
    assert robot_signature(tmp_path,{'a':'hash'})==first
    p.write_text(xml.replace('timestep="0.002"','timestep="0.004"'))
    assert robot_signature(tmp_path,{'a':'hash'})!=first
    p.write_text(xml)
    assert robot_signature(tmp_path,{'a':'other'})!=first


def test_qualification_requires_completed_isolation_and_unchanged_proof(tmp_path):
    paths={
      'qualification':dict(qualified=True),
      'isolation_result':dict(passed=True,returncode=0,source_changed=[],boundary_attempts=[],
          import_violations=[],source_manifest_sha256='frozen'),
      'command':dict(manifest_sha256='frozen',command=['python','-m','simulation_validation.closure_phase','qualify'])}
    env=dict(kind='simulation_closure_phase_acceptance')
    for name,data in paths.items():
        path=tmp_path/(name+'.json');path.write_text(json.dumps(data));env[name]=reference(path)
    assert acceptance_envelope(env)['qualified']
    (tmp_path/'qualification.json').write_text('{}')
    with pytest.raises(ValueError):acceptance_envelope(env)
    with pytest.raises(ValueError):acceptance_envelope({'qualified':True})


def test_repetition_compares_every_physical_sample_not_step_cpu_duration(tmp_path):
    def record(name,value,cpu):
        p=tmp_path/(name+'.jsonl.gz')
        with gzip.open(p,'wt') as f:
            f.write(json.dumps(dict(step=1,simulation_time_sec=.002,phase='pregrasp',
                qpos=[value],mj_step_wall_ns=cpu))+'\n')
        return dict(trace=reference(p),prediction_mj_step_calls=1,simulation_time_sec=.002)
    a=trace_identity(record('a',.1,100))
    assert trace_identity(record('b',.1,900))==a
    assert trace_identity(record('c',.1000000000001,100))!=a
