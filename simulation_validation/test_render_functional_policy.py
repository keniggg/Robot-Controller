"""Bounded wall-time policy checks only; no physics or real-time acceptance."""
import base64
import copy
import importlib.util
from pathlib import Path

import pytest

from . import render_wire_v2 as wire
from .gpu_wire import dumps, sha
from .test_render_wire import request


def functional_session():
    return dict(session_id='render-'+'1'*32, max_frames=100,
                purpose='complete_closure_task', task_clock_mode='physics',
                transport_policy=dict(schema=1, name='source_time_functional_4s_v1',
                                      warm_frame_wall_budget_sec=4.0))


def timed_request(frame_index, budget_ns):
    job = request()
    job['frame_index'] = frame_index
    job['deadline_monotonic_ns'] = job['created_monotonic_ns'] + budget_ns
    return job


@pytest.mark.parametrize('purpose', [None, 'historical_optical_qualification', 'complete_closure_task'])
@pytest.mark.parametrize('frame_index,budget_ns', [(0, 120_000_000_000), (1, 2_000_000_000),
                                                (99, 2_000_000_000)])
def test_default_budget_retains_original_limits(purpose, frame_index, budget_ns):
    session = dict(session_id='render-'+'1'*32, max_frames=100)
    if purpose is not None:
        session.update(purpose=purpose, task_clock_mode='physics')
    assert wire.capture_budget_sec(session, frame_index) == budget_ns / 1e9
    wire.validate_request(timed_request(frame_index, budget_ns), session)
    with pytest.raises(ValueError, match='deadline'):
        wire.validate_request(timed_request(frame_index, budget_ns+1), session)


@pytest.mark.parametrize('frame_index,budget_ns', [(0, 120_000_000_000), (1, 4_000_000_000),
                                                (99, 4_000_000_000)])
def test_explicit_functional_budget_is_bounded(frame_index, budget_ns):
    session = functional_session()
    assert wire.capture_budget_sec(session, frame_index) == budget_ns / 1e9
    wire.validate_request(timed_request(frame_index, budget_ns), session)
    for invalid_budget in (0, -1, budget_ns+1):
        with pytest.raises(ValueError, match='deadline'):
            wire.validate_request(timed_request(frame_index, invalid_budget), session)


@pytest.mark.parametrize('frame_index', [0, 1])
@pytest.mark.parametrize('policy', [None, True, False, [], {},
    dict(schema=1, name='source_time_functional_4s_v1'),
    dict(schema=1, warm_frame_wall_budget_sec=4.0),
    dict(name='source_time_functional_4s_v1', warm_frame_wall_budget_sec=4.0),
    dict(schema=1, name='source_time_functional_4s_v1', warm_frame_wall_budget_sec=4.0,
         unknown=True)])
def test_malformed_or_incomplete_policy_rejected_even_on_first_frame(frame_index, policy):
    session = functional_session()
    session['transport_policy'] = policy
    with pytest.raises(ValueError):
        wire.capture_budget_sec(session, frame_index)
    with pytest.raises(ValueError):
        wire.validate_request(timed_request(frame_index, 2_000_000_000), session)


@pytest.mark.parametrize('frame_index', [0, 1])
@pytest.mark.parametrize('key,value', [
    ('schema', True), ('schema', False), ('schema', 1.0), ('schema', 2), ('schema', '1'),
    ('name', 'source_time_functional_8s_v1'), ('name', None), ('name', True),
    ('warm_frame_wall_budget_sec', True), ('warm_frame_wall_budget_sec', False),
    ('warm_frame_wall_budget_sec', None), ('warm_frame_wall_budget_sec', '4.0'),
    ('warm_frame_wall_budget_sec', float('nan')),
    ('warm_frame_wall_budget_sec', float('inf')),
    ('warm_frame_wall_budget_sec', float('-inf')),
    ('warm_frame_wall_budget_sec', 2.0), ('warm_frame_wall_budget_sec', 4.000000001),
])
def test_unknown_or_invalid_policy_value_rejected(frame_index, key, value):
    session = functional_session()
    session['transport_policy'][key] = value
    with pytest.raises(ValueError):
        wire.capture_budget_sec(session, frame_index)
    with pytest.raises(ValueError):
        wire.validate_request(timed_request(frame_index, 2_000_000_000), session)


@pytest.mark.parametrize('frame_index', [0, 1])
@pytest.mark.parametrize('key,value', [('purpose', None), ('purpose', 'historical_optical_qualification'),
    ('purpose', 'complete_task'), ('purpose', True), ('task_clock_mode', None),
    ('task_clock_mode', 'wall'), ('task_clock_mode', 'source'), ('task_clock_mode', True)])
def test_opt_in_requires_complete_closure_and_physics_clock(frame_index, key, value):
    session = functional_session()
    if value is None:
        del session[key]
    else:
        session[key] = value
    with pytest.raises(ValueError):
        wire.capture_budget_sec(session, frame_index)
    with pytest.raises(ValueError):
        wire.validate_request(timed_request(frame_index, 2_000_000_000), session)


@pytest.mark.parametrize('frame_index', [True, False, -1, 1.0, 10**12+1])
def test_budget_helper_rejects_invalid_frame_index(frame_index):
    with pytest.raises(ValueError):
        wire.capture_budget_sec(functional_session(), frame_index)


def test_policy_changes_only_deadline_admission_and_preserves_state_and_identity():
    session = functional_session()
    job = timed_request(1, 4_000_000_000)
    original_job, original_session = dumps(job), dumps(session)
    original_identity = wire.identity(job)
    state = wire.validate_request(job, session)
    assert state.tobytes() == base64.b64decode(job['state_b64'])
    assert wire.identity(job) == original_identity
    assert dumps(job) == original_job and dumps(session) == original_session
    state[1] = 42.0
    assert wire.validate_request(job, session).tobytes() == base64.b64decode(job['state_b64'])
    default_session = copy.deepcopy(session)
    del default_session['transport_policy']
    with pytest.raises(ValueError, match='deadline'):
        wire.validate_request(job, default_session)


@pytest.mark.parametrize('field,value', [
    ('session_id', 'render-'+'9'*32), ('stamp_ns', 1794361000068000002),
    ('state_sha256', '0'*64), ('state_size', 4), ('state_spec', 2),
    ('frame_index', 100), ('sequence', -1), ('cycle', True),
    ('simulation_time_sec', float('nan')), ('created_monotonic_ns', True),
    ('deadline_monotonic_ns', False), ('kind', 'control'),
    ('transport_policy', dict(schema=1, name='source_time_functional_4s_v1',
                             warm_frame_wall_budget_sec=4.0)),
])
def test_functional_budget_preserves_request_identity_and_state_rejections(field, value):
    job = timed_request(1, 4_000_000_000)
    job[field] = value
    with pytest.raises(ValueError):
        wire.validate_request(job, functional_session())


def test_state_time_mismatch_with_valid_digest_still_rejected():
    job = timed_request(1, 4_000_000_000)
    raw = wire.state_bytes([.069, -.0, 1.2345678901234567])
    job.update(state_b64=base64.b64encode(raw).decode(), state_sha256=sha(raw))
    with pytest.raises(ValueError, match='state and source time'):
        wire.validate_request(job, functional_session())


def test_portable_packaged_render_wire_exports_same_budget_helper(tmp_path, monkeypatch):
    # The Windows kit names the reviewed v2 bytes render_wire.py. Import those
    # exact bytes with the portable gpu_wire dependency and no package context.
    source = Path(wire.__file__).parent
    for original, packaged in [('render_wire_v2.py', 'render_wire.py'),
                               ('gpu_wire.py', 'gpu_wire.py')]:
        (tmp_path/packaged).write_bytes((source/original).read_bytes())
    monkeypatch.syspath_prepend(str(tmp_path))
    spec = importlib.util.spec_from_file_location('unit_packaged_render_wire', tmp_path/'render_wire.py')
    packaged = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(packaged)
    assert packaged.capture_budget_sec({}, 1) == 2.0
    assert packaged.capture_budget_sec(functional_session(), 1) == 4.0
    state = packaged.validate_request(timed_request(1, 4_000_000_000), functional_session())
    assert state.tobytes() == base64.b64decode(request()['state_b64'])
