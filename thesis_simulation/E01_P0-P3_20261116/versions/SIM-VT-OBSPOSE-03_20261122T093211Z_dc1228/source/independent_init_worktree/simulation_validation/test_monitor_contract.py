"""Software-contract tests only. No test here is a physical grasp trial."""
import copy
import pytest

from simulation_validation.monitor_contract import monitor_view, observation_decision
from simulation_validation.monitor_evidence import completed_stage_status


def sample():
    frame=dict(run_id='run-a',model_sha256='model-a',sequence=5,cycle=0,
        mode='live_mj_step',simulation_time_sec=1.,phase='contact_hold',
        telemetry=dict(rgbd=dict(run_id='run-a',model_sha256='model-a',cycle=0,
            simulation_time_sec=.8,frame_index=4),joints=[dict(name='left_finger',kind='slide',
                position=.02,velocity=.01,command=.025,effort=.2)]))
    return frame,dict(run_id='run-a',model_sha256='model-a')


@pytest.mark.parametrize('field,value', [('run_id','other'),('model_sha256','other'),('cycle',1),('simulation_time_sec',1.1)])
def test_mixed_camera_identity_or_future_is_rejected(field,value):
    frame,manifest=sample();frame['telemetry']['rgbd'][field]=value
    with pytest.raises(ValueError):monitor_view(frame,manifest)


@pytest.mark.parametrize('options', [dict(age=3.),dict(paused=True),dict(error='disconnected'),dict(streaming=False)])
def test_frozen_or_replay_state_is_never_live(options):
    frame,manifest=sample();assert not monitor_view(frame,manifest,**options)['live']


def test_finished_reports_last_frame_and_does_not_mutate_input():
    frame,manifest=sample();frame['mode']='finished_mj_step';before=copy.deepcopy(frame)
    view=monitor_view(frame,manifest)
    assert not view['live'] and '已结束' in view['status'] and '末帧' in view['camera_note']
    assert frame==before
    assert view['joints'][0][1:5]==['20.000','10.000','25.000','0.200']


@pytest.mark.parametrize('row,expected', [
    (None,'not_evaluated'),({'returned':False},'not_evaluated'),
    ({'returned':False,'geometry_ok':True,'tabletop_candidate_count':0},'not_evaluated'),
    ({'returned':False,'geometry_ok':True,'tabletop_candidate_count':14},'direct_candidate_available'),
    ({'returned':True},'supplement_required'),({'exception':'test exception'},'blocked')])
def test_decision_is_from_source_evidence_not_visibility(row,expected):
    decision=observation_decision(row)
    assert decision['state']==expected
    assert decision['motion_authorized'] is False and decision['grasp_success'] is None
    assert not decision['reevaluated_in_current_run']


def test_current_decision_requires_actual_record():
    assert not observation_decision(current=True)['reevaluated_in_current_run']
    assert observation_decision({'returned':True},current=True)['reevaluated_in_current_run']


@pytest.mark.parametrize('passed,expected', [(True,'completed'),(False,'stopped')])
def test_terminal_status_preserves_unexecuted_and_blocked_stages(passed,expected):
    task=dict(summary='stage test',stages=[dict(id='move',status='completed'),dict(id='hold',status='running'),
        dict(id='close',status='not_started'),dict(id='lift',status='blocked')])
    output=completed_stage_status(task,dict(passed=passed),'completed')
    assert [s['status'] for s in output['stages']]==['completed',expected,'not_started','blocked']
