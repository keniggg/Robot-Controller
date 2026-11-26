"""Constructed endpoint contracts; actual closure is verified separately."""
from copy import deepcopy
import pytest
from simulation_validation.closure_only_diagnostic import closure_response
from simulation_validation.prediction_terminal import terminal_state


def measurement():
    return dict(classification=dict(two_sided=True),
        gripper=dict(left_object_normal_force_n=.2, right_object_normal_force_n=.2))


def test_partial_result_cannot_claim_lift_or_task_success():
    result=closure_response(measurement(),['loaded_opposed_closure'])
    assert result['partial_simulation_success'] is True
    assert result['lift_tested'] is False
    assert result['lift_success'] is None and result['full_task_success'] is None
    assert result['original_full_protocol_response'] is False


@pytest.mark.parametrize('mode',['no_stage','one_sided','unloaded_left','unloaded_right'])
def test_original_closure_must_have_passed(mode):
    value=measurement();stages=['loaded_opposed_closure']
    if mode=='no_stage':stages=[]
    if mode=='one_sided':value['classification']['two_sided']=False
    if mode=='unloaded_left':value['gripper']['left_object_normal_force_n']=0.
    if mode=='unloaded_right':value['gripper']['right_object_normal_force_n']=0.
    with pytest.raises(ValueError):closure_response(value,stages)


def test_partial_terminal_keeps_untested_lift_null():
    frame=dict(mode='finished_mj_step',run_id='r',model_sha256='h',real_mj_step_calls=20,
        simulation_time_sec=.04,sequence=2,state=[0.])
    report=dict(run_id='r',prediction_model=dict(sha256='h'),prediction_mj_step_calls=20,
        simulation_time_sec=.04,evaluation_scope='through_closure',first_failure=None,
        response=closure_response(measurement(),['loaded_opposed_closure']))
    original=deepcopy(frame);result=terminal_state(frame,report)
    assert frame==original and result['state']==original['state']
    assert result['telemetry']['task']['lift_tested'] is False
    assert result['telemetry']['task']['lift_success'] is None
    assert result['telemetry']['task']['full_task_success'] is None
