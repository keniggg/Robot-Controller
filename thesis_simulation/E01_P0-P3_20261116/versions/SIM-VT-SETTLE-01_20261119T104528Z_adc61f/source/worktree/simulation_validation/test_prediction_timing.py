"""Constructed reference contracts, not physical grasp trials."""
import numpy as np
import pytest
from simulation_validation.prediction_timing import retime_prediction_reference, retime_prediction_segment


@pytest.mark.parametrize('joint', [2, 3, 5])
def test_source_slow_joint_limit_preserves_cartesian_progress_parameter(joint):
    params = {'/robot/strict_execution_max_joint_velocity_rad_s': .08,
              '/robot/strict_execution_joint_velocity_limits_rad_s/Joint'+str(joint+1): .02}
    a = np.linspace(0., 1., 11)
    q = np.zeros((11, 6)); q[:,joint] = a*.03
    old = q.copy()
    mapped, samples, audit = retime_prediction_reference(a, q, .05, params)
    assert np.array_equal(q, old)
    np.testing.assert_allclose(samples[:,joint], mapped*.03, atol=1e-12)
    assert audit['retimed_duration_sec'] >= 1.5
    assert audit['maximum_per_joint_sampled_speed_rad_s'][joint] <= .02+1e-9
    assert np.array_equal(samples[-1], q[-1])
    assert audit['full_task_or_sdk_execution_qualified'] is False


def test_stationary_reference_keeps_all_coordinates():
    q = np.tile(np.arange(6)*.1, (4,1))
    _, actual, audit = retime_prediction_reference(np.linspace(0.,1.,4), q, .1,
        {'/robot/strict_execution_max_joint_velocity_rad_s': .08})
    np.testing.assert_allclose(actual, np.tile(q[0], (len(actual),1)), atol=1e-14)
    assert max(audit['maximum_per_joint_sampled_speed_rad_s']) == 0.


def test_quintic_segment_uses_slow_joint_limit_without_changing_endpoints():
    start=np.zeros(6); end=start.copy(); end[2]=.1
    duration,audit,limits=retime_prediction_segment(start,end,2.34375,
        {'/robot/strict_execution_max_joint_velocity_rad_s': .08,
         '/robot/strict_execution_joint_velocity_limits_rad_s/Joint3': .02})
    assert duration >= 9.375
    assert limits['Joint3'] == .02
    assert audit['limiting_joint'] == 'Joint3'
    assert np.array_equal(start,np.zeros(6)) and end[2] == .1


@pytest.mark.parametrize('a', [[0.,.5,.4,1.], [0.,.3,.5,float('nan')], [.1,.3,.5,1.]])
def test_invalid_progress_rejects_before_any_controller(a):
    with pytest.raises(ValueError, match='monotonic'):
        retime_prediction_reference(a, np.zeros((4,6)), .002, {})
