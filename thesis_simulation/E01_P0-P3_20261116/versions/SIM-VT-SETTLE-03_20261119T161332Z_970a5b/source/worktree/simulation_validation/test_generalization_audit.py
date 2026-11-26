"""Mock reporting-contract tests, not physical or complete-task experiments."""
import copy
import pytest
from simulation_validation.generalization_audit import audit


def fixtures():
    cases=[dict(case_id=str(i),image_region=[i,0],pose_group=0,
        center_and_visibility_preflight_passed=i==0,first_rejection=None if i==0 else 'OUTSIDE_IMAGE',
        grasp_executed=False,grasp_success=None,object_support_axis=i,
        private_nominal_dimensions_m=[.08,.04,.03]) for i in range(2)]
    catalog=dict(cases=cases,real_mj_step_calls=0,full_grasp_trials=0,valid_centered_initializations=1)
    row=dict(run_id='mock',cycle=0,full_autonomous_grasp=False,success=None,grasp_status='BLOCKED',
        metrics=dict(physical_steps=2000,simulated_sec=4.,step_wall_sec=.1),
        stability_qualified=True,termination='completed')
    return catalog,[row]


def test_component_success_never_becomes_grasp_success_or_rate():
    result=audit(*fixtures())
    assert result['physical_components']['stability_qualified']==1
    assert result['complete_unknown_grasp']['success_rate'] is None
    assert not result['complete_unknown_grasp']['deployment_eligible']
    assert result['geometry']['proposed']==2 and result['geometry']['rejected']==1


def test_duplicate_round_cannot_inflate_sample_size():
    c,r=fixtures()
    with pytest.raises(ValueError,match='duplicate physical'):audit(c,r+r)


def test_duplicate_scene_cannot_inflate_coverage():
    c,r=fixtures();c['cases'].append(copy.deepcopy(c['cases'][0]))
    with pytest.raises(ValueError,match='duplicate catalog'):audit(c,r)


@pytest.mark.parametrize('field,value',[('success',True),('full_autonomous_grasp',True),('grasp_status','SUCCESS')])
def test_component_evidence_cannot_be_relabelled_as_task(field,value):
    c,r=fixtures();r[0][field]=value
    with pytest.raises(ValueError,match='cannot certify'):audit(c,r)


def test_missing_and_contradictory_failures_are_not_dropped():
    c,r=fixtures();c['cases'][1]['first_rejection']=None
    with pytest.raises(ValueError,match='missing first'):audit(c,r)
    c,r=fixtures();c['cases'][0]['first_rejection']='FAILED'
    with pytest.raises(ValueError,match='contradictory'):audit(c,r)
