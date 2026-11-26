"""Constructed state-protocol checks, not physics acceptance."""
from copy import deepcopy
import pytest
from simulation_validation.prediction_terminal import terminal_state


def pair():
    frame=dict(mode='finished_mj_step',run_id='run',model_sha256='hash',real_mj_step_calls=4,
               simulation_time_sec=.008,sequence=2,cycle=0,state=[1.,2.],contact_count=3)
    report=dict(run_id='run',prediction_model=dict(sha256='hash'),prediction_mj_step_calls=4,
                simulation_time_sec=.008,first_failure=dict(code='MUJOCO_COLLISION',phase='lift',reason='collision'),
                response=dict(lift_success=False))
    return frame,report


def test_terminal_reason_preserves_every_progress_value():
    frame,report=pair();original=deepcopy(frame)
    result=terminal_state(frame,report)
    assert frame==original
    assert all(result[k]==v for k,v in original.items())
    assert result['telemetry']['task']['summary']=='诊断已停止：MUJOCO_COLLISION'
    assert result['telemetry']['task']['full_task_success'] is None


@pytest.mark.parametrize('field,value', [('mode','live_mj_step'),('run_id','different'),
    ('model_sha256','different'),('real_mj_step_calls',5),('simulation_time_sec',.01)])
def test_live_or_other_session_cannot_be_relabelled(field,value):
    frame,report=pair();frame[field]=value
    with pytest.raises(ValueError):terminal_state(frame,report)


def test_component_success_never_becomes_task_success():
    frame,report=pair();report['first_failure']=None;report['response']['lift_success']=True
    result=terminal_state(frame,report)
    assert result['terminal_outcome']['component_lift_success'] is True
    assert result['terminal_outcome']['full_task_success'] is None
