"""Exact simulation speed provenance; no algorithms, devices or physics run."""
from copy import deepcopy
import json
from pathlib import Path

import pytest

from .evidence import reference, write_new
from .simulation_parameter_record import (
    MEASURED_POLICY, MAIN_ARM_SPEED_POLICY, MAIN_ARM_SPEED_CHANGES,
    MAIN_ARM_SPEED_2X_POLICY, MAIN_ARM_SPEED_2X_CHANGES,
    build_main_arm_speed_record, historical_contract_record)


def records(tmp_path):
    parameters={MEASURED_POLICY:False, '/robot/strict_execution_acceleration_scaling':.3,
        '/robot/strict_execution_max_joint_velocity_rad_s':.08,
        '/robot/unknown_observation_timing/velocity_scaling':.3,
        '/robot/unknown_pregrasp_timing/joint_velocity_rad_s':.04,
        '/alicia_d_driver_node/feedback_max_velocity_rad_s':.3,
        '/gripper/open_position_m':.05, '/robot_description':'frozen-model'}
    parameters.update({path:before for path,before,_ in MAIN_ARM_SPEED_CHANGES})
    original=dict(parameters=parameters,parameters_uploaded=True,launch={'historical':True})
    source=write_new(tmp_path/'original.json',original)
    baseline=deepcopy(original);baseline['parameters'][MEASURED_POLICY]=True
    baseline['parameters_uploaded']=False
    baseline['simulation_derivation']=dict(source=source,
        record_type='derived_simulation_only_parameter_record',
        captured_launch_metadata='historical, not a new hardware launch',
        changes=[dict(path='parameters.'+MEASURED_POLICY,before=False,after=True)],
        production_configuration_changed=False,upload_performed=False)
    baseline_ref=write_new(tmp_path/'baseline.json',baseline)
    authorization=write_new(tmp_path/'authorization.json',dict(schema=1,
        scope='independent simulation only; no production source/configuration or hardware deployment',
        user_instruction='Raise simulation arm speed to validate task handoffs.'))
    plan=dict(schema=1,policy=MAIN_ARM_SPEED_POLICY,baseline_parameters=baseline_ref,
        changes=[dict(path=path.replace('_rad_s/Joint','_rad_s.Joint'),before=before,after=after)
                 for path,before,after in MAIN_ARM_SPEED_CHANGES],
        automatic_retry=False,automatic_tuning=False,hardware_connected=False,lift_tested=False,
        maximum_complete_task_entries=0,simulation_parameter_derivative_only=True,
        speed_candidate_variants=1,physical_tracking_component_required_before_fulltask=True,
        authorization=authorization)
    plan_ref=write_new(tmp_path/'plan.json',plan)
    return source,baseline_ref,plan_ref


def test_builder_changes_only_exact_four_speeds_and_preserves_historical_bytes(tmp_path):
    source,baseline,plan=records(tmp_path)
    before={item['path']:Path(item['path']).read_bytes() for item in (source,baseline,plan)}
    original=json.loads(before[source['path']]);old=json.loads(before[baseline['path']])
    value=build_main_arm_speed_record(baseline,plan)
    changed={key for key,v in value['parameters'].items() if v!=old['parameters'][key]}
    assert changed=={path for path,_,_ in MAIN_ARM_SPEED_CHANGES}
    assert value['parameters'][MEASURED_POLICY] is True
    assert value['launch']==original['launch']
    assert value['simulation_derivation']['source']==source
    record=write_new(tmp_path/'speed.json',value)
    with pytest.raises(ValueError,match='explicit simulation closure phase'):
        historical_contract_record(record)
    origin,refs=historical_contract_record(record,allow_measured_policy_derivation=True)
    assert origin==source
    assert refs==[record,source,baseline,plan,json.loads(before[plan['path']])['authorization']]
    assert historical_contract_record(baseline,allow_measured_policy_derivation=True)==(source,[baseline,source])
    assert historical_contract_record(source)==(source,[])
    for path,raw in before.items():assert Path(path).read_bytes()==raw


@pytest.mark.parametrize('change',[
    'extra_parameter','missing_parameter','acceleration','global_cap','observation','pregrasp',
    'feedback','gripper','model','metadata','numeric_true','speed_bool','speed_nan',
    'wrong_policy','wrong_record_type','missing_change','extra_change','hidden_derivation',
    'changed_plan_ref','changed_authorization_ref','nested_source','source_hash',
    'upload','production'])
def test_speed_record_rejects_every_unlisted_change(tmp_path,change):
    source,baseline,plan=records(tmp_path);value=build_main_arm_speed_record(baseline,plan)
    p=value['parameters'];d=value['simulation_derivation']
    if change=='extra_parameter':p['/skip_check']=True
    elif change=='missing_parameter':del p['/robot_description']
    elif change=='acceleration':p['/robot/strict_execution_acceleration_scaling']=.6
    elif change=='global_cap':p['/robot/strict_execution_max_joint_velocity_rad_s']=.32
    elif change=='observation':p['/robot/unknown_observation_timing/velocity_scaling']=1.2
    elif change=='pregrasp':p['/robot/unknown_pregrasp_timing/joint_velocity_rad_s']=.16
    elif change=='feedback':p['/alicia_d_driver_node/feedback_max_velocity_rad_s']=1.2
    elif change=='gripper':p['/gripper/open_position_m']=.06
    elif change=='model':p['/robot_description']='other-model'
    elif change=='metadata':value['launch']['historical']=False
    elif change=='numeric_true':p[MEASURED_POLICY]=1
    elif change=='speed_bool':p[MAIN_ARM_SPEED_CHANGES[0][0]]=True
    elif change=='speed_nan':p[MAIN_ARM_SPEED_CHANGES[0][0]]=float('nan')
    elif change=='wrong_policy':d['policy']='arbitrary_speed'
    elif change=='wrong_record_type':d['record_type']='derived_simulation_only_parameter_record'
    elif change=='missing_change':d['changes'].pop()
    elif change=='extra_change':d['changes'].append(dict(path='parameters./other',before=0,after=1))
    elif change=='hidden_derivation':d['hidden_permission']=True
    elif change=='changed_plan_ref':d['plan']['sha256']='0'*64
    elif change=='changed_authorization_ref':d['authorization']['sha256']='0'*64
    elif change=='nested_source':d['source']=baseline
    elif change=='source_hash':d['source']['sha256']='0'*64
    elif change=='upload':value['parameters_uploaded']=True
    elif change=='production':d['production_configuration_changed']=True
    path=tmp_path/'speed.json';path.write_text(json.dumps(value))
    with pytest.raises(ValueError):
        historical_contract_record(reference(path),allow_measured_policy_derivation=True)


@pytest.mark.parametrize('target',['original','baseline','plan','authorization'])
def test_changed_provenance_bytes_rejected_even_when_speed_record_is_unchanged(tmp_path,target):
    source,baseline,plan=records(tmp_path)
    record=write_new(tmp_path/'speed.json',build_main_arm_speed_record(baseline,plan))
    path=tmp_path/(target+'.json');path.write_bytes(path.read_bytes()+b' ')
    with pytest.raises(ValueError,match='source bytes changed'):
        historical_contract_record(record,allow_measured_policy_derivation=True)


@pytest.mark.parametrize('change',[
    'policy','baseline_hash','missing_change','extra_change','typed_before','typed_flag',
    'hardware','ordinary_scope','no_authorization','wrong_authorization_scope','extra_ref_field'])
def test_builder_requires_exact_frozen_plan_and_authorization(tmp_path,change):
    _,baseline,plan_ref=records(tmp_path)
    plan=json.loads((tmp_path/'plan.json').read_bytes())
    if change=='policy':plan['policy']='arbitrary_speed'
    elif change=='baseline_hash':plan['baseline_parameters']['sha256']='0'*64
    elif change=='missing_change':plan['changes'].pop()
    elif change=='extra_change':plan['changes'].append(dict(path='/gripper/speed',before=1,after=4))
    elif change=='typed_before':plan['changes'][0]['before']=True
    elif change=='typed_flag':plan['simulation_parameter_derivative_only']=1
    elif change=='hardware':plan['hardware_connected']=True
    elif change=='ordinary_scope':plan['simulation_parameter_derivative_only']=False
    elif change=='no_authorization':del plan['authorization']
    elif change=='wrong_authorization_scope':
        auth=json.loads((tmp_path/'authorization.json').read_bytes());auth['scope']='production'
        (tmp_path/'authorization.json').write_text(json.dumps(auth))
        plan['authorization']=reference(tmp_path/'authorization.json')
    elif change=='extra_ref_field':plan['authorization']['unchecked']=True
    (tmp_path/'plan.json').write_text(json.dumps(plan))
    with pytest.raises(ValueError):
        build_main_arm_speed_record(baseline,reference(tmp_path/'plan.json'))


@pytest.mark.parametrize('change',['wrong_before','missing_before','nested_baseline','already_speed'])
def test_builder_requires_original_speed_values_and_measured_only_baseline(tmp_path,change):
    source,baseline_ref,plan_ref=records(tmp_path)
    original=json.loads((tmp_path/'original.json').read_bytes())
    baseline=json.loads((tmp_path/'baseline.json').read_bytes())
    plan=json.loads((tmp_path/'plan.json').read_bytes())
    key=MAIN_ARM_SPEED_CHANGES[0][0]
    if change in ('wrong_before','missing_before'):
        if change=='wrong_before':original['parameters'][key]=.4
        else:del original['parameters'][key]
        (tmp_path/'original.json').write_text(json.dumps(original))
        baseline['parameters']=dict(original['parameters'],**{MEASURED_POLICY:True})
        baseline['simulation_derivation']['source']=reference(tmp_path/'original.json')
    elif change=='nested_baseline':baseline['simulation_derivation']['source']=baseline_ref
    elif change=='already_speed':baseline=build_main_arm_speed_record(baseline_ref,plan_ref)
    (tmp_path/'baseline.json').write_text(json.dumps(baseline))
    baseline_ref=reference(tmp_path/'baseline.json');plan['baseline_parameters']=baseline_ref
    (tmp_path/'plan.json').write_text(json.dumps(plan))
    with pytest.raises(ValueError):
        build_main_arm_speed_record(baseline_ref,reference(tmp_path/'plan.json'))


def twofold_records(tmp_path):
    source,baseline,previous=records(tmp_path)
    plan=json.loads(Path(previous['path']).read_bytes())
    plan.update(policy=MAIN_ARM_SPEED_2X_POLICY, previous_speed_plan=previous,
        changes=[dict(path=path.replace('_rad_s/Joint','_rad_s.Joint'),before=before,after=after)
                 for path,before,after in MAIN_ARM_SPEED_2X_CHANGES])
    return source,baseline,previous,write_new(tmp_path/'plan_2x.json',plan)


def test_twofold_exact_record_uses_separate_plan_same_authorization_and_unchanged_baseline(tmp_path):
    source,baseline,previous,plan=twofold_records(tmp_path)
    frozen={r['path']:Path(r['path']).read_bytes() for r in (source,baseline,previous,plan)}
    old=build_main_arm_speed_record(baseline,previous)
    value=build_main_arm_speed_record(baseline,plan)
    expected=json.loads(frozen[baseline['path']])['parameters']
    expected.update({path:after for path,_,after in MAIN_ARM_SPEED_2X_CHANGES})
    assert value['parameters']==expected
    assert value['simulation_derivation']['policy']==MAIN_ARM_SPEED_2X_POLICY
    assert value['simulation_derivation']['authorization']==old['simulation_derivation']['authorization']
    assert value['simulation_derivation']['previous_speed_plan']==previous
    record=write_new(tmp_path/'speed_2x.json',value)
    with pytest.raises(ValueError,match='explicit simulation closure phase'):
        historical_contract_record(record)
    assert historical_contract_record(record,allow_measured_policy_derivation=True)==(
        source,[record,source,baseline,plan,value['simulation_derivation']['authorization'],previous])
    assert build_main_arm_speed_record(baseline,previous)==old
    for path,raw in frozen.items():assert Path(path).read_bytes()==raw


@pytest.mark.parametrize('change',['mixed_4x_scaling','mixed_4x_joint','global_cap','acceleration',
    'observation','gripper','claimed_upload','wrong_policy'])
def test_twofold_record_rejects_mixed_or_unlisted_changes(tmp_path,change):
    _,baseline,_,plan=twofold_records(tmp_path)
    value=build_main_arm_speed_record(baseline,plan)
    keys={'mixed_4x_scaling':('/robot/strict_execution_velocity_scaling',.8),
          'mixed_4x_joint':('/robot/strict_execution_joint_velocity_limits_rad_s/Joint4',.08),
          'global_cap':('/robot/strict_execution_max_joint_velocity_rad_s',.16),
          'acceleration':('/robot/strict_execution_acceleration_scaling',.6),
          'observation':('/robot/unknown_observation_timing/velocity_scaling',.6),
          'gripper':('/gripper/open_position_m',.04)}
    if change in keys:
        key,new=keys[change];value['parameters'][key]=new
    elif change=='claimed_upload':value['parameters_uploaded']=True
    else:value['simulation_derivation']['policy']=MAIN_ARM_SPEED_POLICY
    record=write_new(tmp_path/'bad_2x.json',value)
    with pytest.raises(ValueError):
        historical_contract_record(record,allow_measured_policy_derivation=True)


@pytest.mark.parametrize('change',['arbitrary_scaling','mixed_joint','missing_previous',
    'previous_policy','previous_hash','different_authorization','typed_flag','previous_plan_changed'])
def test_twofold_plan_requires_exact_new_contrast_and_original_authorization(tmp_path,change):
    _,baseline,previous,plan_ref=twofold_records(tmp_path)
    plan=json.loads(Path(plan_ref['path']).read_bytes())
    if change=='arbitrary_scaling':plan['changes'][0]['after']=.6
    elif change=='mixed_joint':plan['changes'][1]['after']=.08
    elif change=='missing_previous':del plan['previous_speed_plan']
    elif change=='previous_policy':plan['previous_speed_plan']=plan_ref
    elif change=='previous_hash':plan['previous_speed_plan']['sha256']='0'*64
    elif change=='different_authorization':
        plan['authorization']=write_new(tmp_path/'other_authorization.json',
            json.loads(Path(plan['authorization']['path']).read_bytes()))
    elif change=='typed_flag':plan['physical_tracking_component_required_before_fulltask']=1
    else:Path(previous['path']).write_bytes(Path(previous['path']).read_bytes()+b' ')
    bad=write_new(tmp_path/'bad_plan_2x.json',plan)
    with pytest.raises(ValueError):build_main_arm_speed_record(baseline,bad)
