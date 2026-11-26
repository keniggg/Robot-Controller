"""Constructed report classification, no physical success assertions."""
import pytest
from simulation_validation.result_classification import classify


@pytest.mark.parametrize('termination,expected',[
    ('A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED','blocked_unimplemented_simulation_boundary'),
    ('VIRTUAL_TRAJECTORY_CONTROLLER_NOT_IMPLEMENTED','blocked_unimplemented_simulation_boundary'),
    ('WALL_BUDGET','bounded_timeout'),
    ('ORIGINAL_PREVIEW_WAIT_TIMEOUT','bounded_timeout'),
    ('ORIGINAL_ATTEMPT_RETURNED:3','run_stopped_unclassified'),
    ('NONFINITE_STATE','baseline_limit_or_numeric_stop'),
    ('CONTROL_LIMIT','baseline_limit_or_numeric_stop'),
    ('ORIGINAL_PLANNING_RETURNED_WITHOUT_EXECUTABLE_PLAN:COLLISION','production_planning_rejected'),
    ('PRODUCTION_TARGET_RETIRED_REQUIRES_NEW_GENERATION','production_perception_rejected'),
    ('ORIGINAL_TASK_RETURNED:failed','production_task_returned'),
    ('ORIGINAL_TASK_RETURNED:success','production_task_returned'),
    ('ASYNC_CALLBACK_FAILED:unavailable action','production_callback_failed'),
    ('MUJOCO_NUMERICAL_INSTABILITY','baseline_limit_or_numeric_stop'),
    ('PHYSICAL_APERTURE_LIMIT','baseline_limit_or_numeric_stop'),
    ('unknown adapter failure','run_stopped_unclassified'),
])
def test_first_failure_categories_remain_distinct(termination,expected):
    worker=dict(completed_without_numeric_or_limit_failure=False,rounds=[dict(termination=termination)])
    assert classify(None,0,dict(passed=True),worker)==expected
    # A genuine isolation failure can never be relabelled as a routine block.
    assert classify(None,0,dict(passed=False),worker)=='infrastructure_error'


def test_component_completion_is_not_grasp_success():
    worker=dict(completed_without_numeric_or_limit_failure=True,rounds=[dict(termination='completed')])
    assert classify(None,0,dict(passed=True),worker)=='completed_component_measurement'


def test_cooperative_host_deadline_requires_successful_isolation_audit():
    error=dict(type='TimeoutError',message='overall_wall_budget')
    worker=dict(completed_without_numeric_or_limit_failure=False,
        rounds=[dict(termination='WALL_BUDGET')])
    assert classify(error,0,dict(passed=True),worker)=='bounded_timeout'
    assert classify(error,124,dict(passed=True),worker)=='infrastructure_error'
    assert classify(error,0,dict(passed=False),worker)=='infrastructure_error'
    worker['rounds'][0]['termination']='NONFINITE_STATE'
    assert classify(error,0,dict(passed=True),worker)=='baseline_limit_or_numeric_stop'
    worker['rounds']=[]
    assert classify(error,0,dict(passed=True),worker)=='infrastructure_error'
    worker['completed_without_numeric_or_limit_failure']=True
    assert classify(error,0,dict(passed=True),worker)=='infrastructure_error'
