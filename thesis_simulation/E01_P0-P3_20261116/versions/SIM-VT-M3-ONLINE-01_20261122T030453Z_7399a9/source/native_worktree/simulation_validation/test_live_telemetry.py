"""Display-scope contracts only, no physics or grasp acceptance."""
import pytest
from .live_telemetry import task_status


@pytest.mark.parametrize('phase', ['initialized', 'between_rounds', 'finished'])
def test_nonrunning_phases_do_not_report_running_hold(phase):
    state = task_status(phase, camera_accepted=True, nominal_camera=True)
    assert all(row['status'] != 'running' for row in state['stages'])
    assert state['autonomous_grasp_started'] is False


def test_nominal_optics_acceptance_does_not_promote_to_task_or_hardware_success():
    state = task_status('gravity_hold', camera_accepted=True, nominal_camera=True)
    stages = {row['id']: row for row in state['stages']}
    assert stages['sensor']['status'] == 'completed'
    assert stages['hold']['status'] == 'running'
    for key in ('perception', 'supplement', 'approach', 'close', 'lift'):
        assert stages[key]['status'] == 'not_started'
    assert any('不代表真实手眼标定已验收' in reason for reason in state['blockers'])


def test_failed_nominal_optics_remains_blocked():
    state = task_status('gravity_hold', camera_accepted=False, nominal_camera=True)
    sensor = next(row for row in state['stages'] if row['id'] == 'sensor')
    assert sensor['status'] == 'blocked'
