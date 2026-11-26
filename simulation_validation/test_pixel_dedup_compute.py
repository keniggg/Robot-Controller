import numpy as np
import pytest

from simulation_validation.pixel_dedup_compute import unique_pixels, support_projection


@pytest.mark.parametrize('shape', [(0, 2), (1, 2), (2000, 2), (100000, 2)])
@pytest.mark.parametrize('layout', ['contiguous', 'slice', 'readonly'])
def test_exact_sorted_pixels_and_input_preservation(shape, layout):
    a = np.random.default_rng(28).integers(-200, 400, (shape[0], 4), dtype=np.int64)
    a = a[:, ::2] if layout == 'slice' else a[:, :2].copy()
    if layout == 'readonly':
        a.setflags(write=False)
    before = a.tobytes()
    try:
        expected = np.unique(a, axis=0)
    except ValueError as error:
        with pytest.raises(ValueError) as actual:
            unique_pixels(a, axis=0)
        assert str(actual.value) == str(error)
    else:
        assert np.array_equal(unique_pixels(a, axis=0), expected)
    assert a.tobytes() == before


@pytest.mark.parametrize('rows', [
    [[-2**63, 0], [2**63-1, 0]],
    [[0, -2**63], [0, 2**63-1]],
    [[-2**63, -2**63], [-2**63+1, -2**63+1]],
    [[2**63-2, 2**63-1], [2**63-1, 2**63-2]],
    [[0, 0], [2**32, 2**32]],
])
def test_integer_boundaries_and_overflow_fallback(rows):
    a = np.array(rows, dtype=np.int64)
    assert np.array_equal(unique_pixels(a, axis=0), np.unique(a, axis=0))


@pytest.mark.parametrize('dtype', ['float64', 'int32', '>i8'])
def test_other_types_keep_original_numpy(dtype):
    a = np.array([[2, 4], [1, 3], [2, 4]], dtype=dtype)
    assert np.array_equal(unique_pixels(a, axis=0), np.unique(a, axis=0))


def test_other_options_keep_counts_and_indices():
    a = np.array([[2, 4], [1, 3], [2, 4]])
    options = dict(axis=0, return_index=True, return_inverse=True, return_counts=True)
    assert all(np.array_equal(x, y) for x, y in
               zip(unique_pixels(a, **options), np.unique(a, **options)))


def test_original_function_body_defaults_and_numpy_unchanged():
    from alicia_flexible_grasp.robot.observation_view_guard import (
        validate_observation_support_projection as original)
    adapted = support_projection()
    assert adapted.__code__ is original.__code__
    assert adapted.__kwdefaults__ is original.__kwdefaults__
    assert original.__globals__['np'] is np
    assert adapted.__globals__ is not original.__globals__


@pytest.mark.parametrize('points', [None, [], [[float('nan'), 0., 0.]]])
def test_rejections_and_audits_identical(points):
    from alicia_flexible_grasp.robot.observation_view_guard import (
        validate_observation_support_projection as original)
    calls = []
    for fn in (original, support_projection()):
        with pytest.raises(ValueError) as e:
            fn(np.eye(4), points, [.2, 0, 0], [400, 400, 320, 240], 640, 480)
        calls.append((type(e.value), str(e.value), e.value.audit))
    assert calls[0] == calls[1]


def test_install_requires_isolation(tmp_path, monkeypatch):
    from simulation_validation.pixel_dedup_compute import install
    monkeypatch.delenv('INTEGRATED_SANDBOX', raising=False)
    with pytest.raises(RuntimeError, match='isolated'):
        install(tmp_path/'receipt.json')
    assert not list(tmp_path.iterdir())


def test_install_and_capture_restore_in_reverse_order(tmp_path):
    from alicia_grasp_modes import reachable_observation_views as module
    from simulation_validation.pixel_dedup_compute import install
    from simulation_validation.observation_search_capture import ObservationSearchCapture
    original = module.generate_reachable_observation_views
    restore = install(tmp_path/'receipt.json')
    replacement = module.generate_reachable_observation_views
    try:
        assert replacement.__code__ is original.__code__
        recorder = ObservationSearchCapture(tmp_path/'capture', '<unused/>', module=module)
        recorder.close()
        assert module.generate_reachable_observation_views is replacement
    finally:
        restore()
    assert module.generate_reachable_observation_views is original
