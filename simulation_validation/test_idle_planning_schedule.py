from copy import deepcopy
import pytest
from simulation_validation.idle_planning_schedule import idle_delay_seconds, validate_delay, initial_targets_match


def snapshot():
    return dict(phase='production_sensor_and_planning_integration',start_response=None,
        status=dict(planning_requested=True,task_start_requested=False,autonomous_grasp_started=False))


def test_default_has_no_wait_and_explicit_idle_wait_does_not_modify_inputs():
    data=snapshot();before=deepcopy(data)
    assert idle_delay_seconds(0.,data,initial_targets_unchanged=True)==0.
    assert idle_delay_seconds(20.,data,initial_targets_unchanged=True)==.020
    assert data==before


@pytest.mark.parametrize('field,value',[
    ('phase','MOVE_PREGRASP'),('phase','COMPLIANT_CLOSE'),('phase','UNKNOWN'),
    ('start_response',{'success':True}),('planning_requested',False),
    ('task_start_requested',True),('autonomous_grasp_started',True),
    ('planning_requested',1),('task_start_requested',0),('autonomous_grasp_started',0)])
def test_execution_unknown_and_untyped_states_do_not_yield(field,value):
    data=snapshot()
    (data if field in data else data['status'])[field]=value
    assert idle_delay_seconds(20.,data,initial_targets_unchanged=True)==0.


@pytest.mark.parametrize('data',[None,{},dict(status=None),dict(status={})])
def test_missing_feedback_never_establishes_idle_permission(data):
    assert idle_delay_seconds(20.,data,initial_targets_unchanged=True)==0.


@pytest.mark.parametrize('unchanged',[False,None,1,0])
def test_changed_or_unproven_command_targets_do_not_yield(unchanged):
    assert idle_delay_seconds(20.,snapshot(),initial_targets_unchanged=unchanged)==0.


@pytest.mark.parametrize('value',[True,False,-1.,1.,21.,float('nan'),float('inf'),'20'])
def test_only_two_predeclared_delay_values_are_permitted(value):
    with pytest.raises(ValueError):validate_delay(value,closure_phase=True)


def test_yield_requires_explicit_isolated_phase():
    validate_delay(0.,closure_phase=False)
    with pytest.raises(ValueError):validate_delay(20.,closure_phase=False)


def test_original_gap_half_gap_roundoff_is_only_a_scheduling_match():
    initial=[-.5,.4,-.23,-.51,-.40,1.65,-.0225,.0225]
    current=initial[:];current[-2:]=[-.022500000000000003,.022500000000000003]
    before=current[:]
    assert initial_targets_match(current,initial)
    assert current==before and current!=initial
    current[0]+=1e-12
    assert not initial_targets_match(current,initial)


@pytest.mark.parametrize('current',[[0.]*7,[float('nan')]*8,[float('inf')]*8,[1e-12]*8])
def test_initial_targets_missing_invalid_or_changed_cannot_yield(current):
    assert not initial_targets_match(current,[0.]*8)
