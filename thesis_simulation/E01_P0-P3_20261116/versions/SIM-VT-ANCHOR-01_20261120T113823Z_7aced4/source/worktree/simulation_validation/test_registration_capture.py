import json
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation import registration_capture as capture
from simulation_validation.observation_search_capture import decode


def measured_arguments():
    from alicia_flexible_grasp.vision.multiview_surface import (
        SurfaceView, RegistrationConfig, fused_surface_from_view)
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    identity = TargetTrackIdentity(2, 'measured')
    x, y = np.meshgrid(np.linspace(0., .03, 12), np.linspace(0., .02, 10))
    points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, .01)))
    reference = SurfaceView(identity, 100, points, [0., 0., 1.], 0., 20)
    moving = SurfaceView(identity, 200, points+[.001, 0., 0.], [0., 0., 1.], 0., 20)
    return dict(surface=fused_surface_from_view(reference), reference=reference,
                observation=moving, config=RegistrationConfig())


def measured_registration(surface, reference, observation, *, config):
    from alicia_flexible_grasp.vision.multiview_surface import append_registered_view
    result, fused = append_registered_view(surface, reference, observation, config=config)
    return result, fused, None, None


def test_actual_registration_and_immutable_point_bytes_survive_capture(tmp_path):
    args = measured_arguments()
    expected = measured_registration(**args)
    remote = SimpleNamespace(_compute_near_field_registration=measured_registration)
    observer = capture.RegistrationCapture(remote, tmp_path/'record')
    actual = remote._compute_near_field_registration(**args)
    assert actual[0].ok == expected[0].ok
    assert np.array_equal(actual[0].transform_base, expected[0].transform_base)
    observer.close()
    saved = json.loads((tmp_path/'record/call_001/record.json').read_bytes())
    restored = decode(saved['arguments'])
    for name in ('reference', 'observation'):
        assert restored[name]['points_base'].tobytes() == args[name].points_base.tobytes()
        assert not restored[name]['points_base'].flags.writeable
        assert not args[name].points_base.flags.writeable
    assert saved['execution_authority'] is False
    assert remote._compute_near_field_registration is measured_registration


def test_record_limit_never_changes_original_calls_or_result_identity(tmp_path):
    args = measured_arguments(); token = measured_registration(**args); calls = []
    def original(*a, **kw):
        assert kw['reference'] is args['reference']
        calls.append(kw)
        return token
    remote = SimpleNamespace(_compute_near_field_registration=original)
    observer = capture.RegistrationCapture(remote, tmp_path/'record')
    observer.maximum_records = 1
    for _ in range(3):
        assert remote._compute_near_field_registration(**args) is token
    observer.close()
    assert len(calls) == 3
    assert len(list((tmp_path/'record').glob('call_*'))) == 1
    assert json.loads((tmp_path/'record/results.json').read_bytes())['recording_complete'] is False


@pytest.mark.parametrize('raises', [False, True])
def test_record_failure_preserves_result_or_original_exception(tmp_path, monkeypatch, raises):
    error = RuntimeError('original registration failure')
    token = (None, None, None, None)
    def original(**kw):
        if raises:
            raise error
        return token
    remote = SimpleNamespace(_compute_near_field_registration=original)
    observer = capture.RegistrationCapture(remote, tmp_path/'record')
    def broken(*a, **kw):
        raise OSError('recording failed')
    monkeypatch.setattr(capture, 'encode', broken)
    if raises:
        with pytest.raises(RuntimeError) as caught:
            remote._compute_near_field_registration()
        assert caught.value is error
    else:
        assert remote._compute_near_field_registration() is token
    assert 'capture_error' in observer.rows[0]
    observer.close()


def test_capture_is_instance_local_and_restores_inherited_static_method(tmp_path):
    class Remote:
        _compute_near_field_registration = staticmethod(measured_registration)
    first, second = Remote(), Remote()
    observer = capture.RegistrationCapture(first, tmp_path/'record')
    assert second._compute_near_field_registration is measured_registration
    first._compute_near_field_registration(**measured_arguments())
    observer.close()
    assert '_compute_near_field_registration' not in first.__dict__
    assert first._compute_near_field_registration is measured_registration
