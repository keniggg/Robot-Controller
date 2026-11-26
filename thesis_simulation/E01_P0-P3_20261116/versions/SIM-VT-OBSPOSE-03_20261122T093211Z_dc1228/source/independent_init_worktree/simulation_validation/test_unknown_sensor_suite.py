"""Mock orchestration/analytic geometry contracts, not physics/grasp tests."""
import numpy as np
import pytest

from simulation_validation.camera_model_audit import triangle_hits
from simulation_validation.unknown_sensor_suite import classify


@pytest.mark.parametrize('isolation,result,expected', [
    ({'passed': True, 'returncode': 0}, {'sensor_acceptance': True}, 'sensor_preflight_passed'),
    ({'passed': False, 'returncode': 1}, {'sensor_acceptance': False}, 'virtual_camera_input_rejected'),
    ({'passed': False, 'returncode': 124}, {'sensor_acceptance': False}, 'sensor_worker_timeout'),
    ({'passed': False, 'returncode': 1}, None, 'sensor_worker_error'),
    ({'passed': True, 'returncode': 0}, {'sensor_acceptance': None}, 'missing_sensor_acceptance'),
    ({'passed': True, 'returncode': 0, 'source_changed': ['model.py']},
     {'sensor_acceptance': True}, 'isolation_or_source_failure'),
    ({'passed': False, 'returncode': 1, 'boundary_attempts': ['network']},
     {'sensor_acceptance': False}, 'isolation_or_source_failure'),
])
def test_first_failure_is_not_overwritten_by_later_or_partial_success(isolation, result, expected):
    assert classify(isolation, result) == expected


def test_independent_mesh_intersections_preserve_front_and_back_faces():
    triangles = np.array([[[-1., -1., 2.], [1., -1., 2.], [0., 1., 2.]],
                          [[-1., -1., 3.], [0., 1., 3.], [1., -1., 3.]],
                          [[-1., -1., -1.], [1., -1., -1.], [0., 1., -1.]],
                          [[4., 4., 1.], [5., 4., 1.], [4., 5., 1.]]])
    assert triangle_hits(np, triangles, np.zeros(3), np.array([0., 0., 1.])) == [
        (0, 2., False), (1, 3., True)]
    assert triangle_hits(np, triangles, np.zeros(3), np.array([1., 0., 0.])) == []
