"""Declared functional capture bounds over frozen inputs; no GPU/physics claim."""
import base64
from copy import deepcopy
import importlib.util
from pathlib import Path

import pytest

from . import render_wire_v2 as wire
from .gpu_wire import dumps
from .test_render_functional_policy import timed_request
from .test_render_functional_integration import parent_fixture


def session30():
    return dict(session_id='render-'+'1'*32, max_frames=100,
        purpose='complete_closure_task', task_clock_mode='physics',
        transport_policy=dict(schema=1, name='source_time_functional_30s_v1',
            warm_frame_wall_budget_sec=30.0))


@pytest.mark.parametrize('policy,budget', [(None, 2.0),
    ('source_time_functional_4s_v1', 4.0), ('source_time_functional_30s_v1', 30.0)])
def test_declared_budget_preserves_first_frame_and_existing_defaults(policy, budget):
    session = session30()
    if policy is None:
        del session['transport_policy']
    else:
        session['transport_policy'].update(name=policy, warm_frame_wall_budget_sec=budget)
    before = dumps(session)
    assert wire.capture_budget_sec(session, 0) == 120.0
    assert wire.capture_budget_sec(session, 1) == budget
    assert wire.capture_budget_sec(session, 99) == budget
    assert dumps(session) == before


@pytest.mark.parametrize('frame_index,budget_ns', [(0,120_000_000_000),
    (1,30_000_000_000), (99,30_000_000_000)])
def test_thirty_second_requests_have_one_bounded_original_exposure(frame_index,budget_ns):
    session = session30(); job = timed_request(frame_index, budget_ns)
    before, before_session = dumps(job), dumps(session)
    identity = wire.identity(job)
    actual = wire.validate_request(job, session)
    assert actual.tobytes() == base64.b64decode(job['state_b64'])
    assert wire.identity(job) == identity
    assert dumps(job) == before and dumps(session) == before_session
    for invalid in (0, -1, budget_ns+1):
        with pytest.raises(ValueError, match='deadline'):
            wire.validate_request(timed_request(frame_index, invalid), session)


@pytest.mark.parametrize('frame_index',[0,1])
@pytest.mark.parametrize('field,value', [('purpose',None),
    ('purpose','historical_optical_qualification'), ('purpose','complete_task'),
    ('task_clock_mode',None), ('task_clock_mode','wall'), ('task_clock_mode','source')])
def test_thirty_seconds_cannot_leak_into_history_or_nonphysics_scope(frame_index,field,value):
    session = session30()
    if value is None:del session[field]
    else:session[field] = value
    with pytest.raises(ValueError):wire.capture_budget_sec(session,frame_index)
    with pytest.raises(ValueError):
        wire.validate_request(timed_request(frame_index,2_000_000_000),session)


@pytest.mark.parametrize('field,value', [('schema',True),('schema',1.0),('schema',2),
    ('name','source_time_functional_8s_v1'), ('name','source_time_functional_30s_v2'),
    ('warm_frame_wall_budget_sec',True), ('warm_frame_wall_budget_sec',None),
    ('warm_frame_wall_budget_sec','30.0'), ('warm_frame_wall_budget_sec',float('nan')),
    ('warm_frame_wall_budget_sec',float('inf')), ('warm_frame_wall_budget_sec',4.0),
    ('warm_frame_wall_budget_sec',29.999999999), ('warm_frame_wall_budget_sec',30.000000001)])
def test_thirty_seconds_is_exact_opt_in_not_arbitrary_timeout(field,value):
    session = session30();session['transport_policy'][field] = value
    with pytest.raises(ValueError):wire.capture_budget_sec(session,0)
    with pytest.raises(ValueError):wire.validate_request(timed_request(1,2_000_000_000),session)


@pytest.mark.parametrize('change',['missing','extra','null'])
def test_thirty_second_policy_keeps_exact_keys(change):
    session = session30()
    if change == 'missing':del session['transport_policy']['warm_frame_wall_budget_sec']
    elif change == 'extra':session['transport_policy']['renew_on_receive'] = True
    else:session['transport_policy'] = None
    with pytest.raises(ValueError):wire.capture_budget_sec(session,1)


def test_portable_windows_protocol_has_identical_policy_and_state_contract(tmp_path,monkeypatch):
    root = Path(wire.__file__).parent
    for source,target in [('render_wire_v2.py','render_wire.py'),('gpu_wire.py','gpu_wire.py')]:
        (tmp_path/target).write_bytes((root/source).read_bytes())
    monkeypatch.syspath_prepend(str(tmp_path))
    spec = importlib.util.spec_from_file_location('portable_thirty_second_render_wire',tmp_path/'render_wire.py')
    portable = importlib.util.module_from_spec(spec);spec.loader.exec_module(portable)
    assert (tmp_path/'render_wire.py').read_bytes() == Path(wire.__file__).read_bytes()
    session = session30();job = timed_request(1,30_000_000_000)
    before = dumps(job)
    assert portable.capture_budget_sec(session,1) == wire.capture_budget_sec(session,1) == 30.
    assert portable.capture_budget_sec({},1) == 2.
    assert portable.validate_request(job,session).tobytes() == wire.validate_request(job,session).tobytes()
    assert dumps(job) == before
    with pytest.raises(ValueError):portable.validate_request(timed_request(1,30_000_000_001),session)


def test_parent_pipe_uses_original_capture_budget_after_six_second_prior_delay(tmp_path,monkeypatch):
    parent,data,began,sent,arrays = parent_fixture(tmp_path,monkeypatch,
        functional=True,age_sec=6.3,decode_sec=.05)
    parent.render_session['transport_policy'] = deepcopy(session30()['transport_policy'])
    before = data.state.tobytes()
    latest = parent.update(data,0,34,force=True,capture_monotonic_ns=began)
    request,raw,deadline = sent[0]
    assert request['capture_monotonic_ns'] == began and deadline == 130.
    assert raw == before == data.state.tobytes()
    assert latest['stamp_ns'] == parent.epoch_ns+68_000_000
    assert latest['simulation_time_sec'] == .068
    for key,original in arrays.items():
        assert parent.packet[0][key].tobytes() == original.tobytes()
        assert parent.packet[0][key].dtype == original.dtype
    row, = parent.warm_capture_overrun_records
    assert row['capture_monotonic_ns'] == began and row['selected_budget_sec'] == 30.
    assert row['capture_wall_sec'] == 6.35 and row['accepted'] is True
    assert parent.metrics()['sensor_process']['real_time_accepted'] is False


@pytest.mark.parametrize('age,decode',[(30.1,0.),(29.9,.2),(29.9,.1)])
def test_dispatch_and_decode_delay_cannot_restart_thirty_second_budget(tmp_path,monkeypatch,age,decode):
    parent,data,began,sent,_ = parent_fixture(tmp_path,monkeypatch,
        functional=True,age_sec=age,decode_sec=decode)
    parent.render_session['transport_policy'] = deepcopy(session30()['transport_policy'])
    before = data.state.tobytes()
    with pytest.raises(TimeoutError):parent.update(data,0,34,force=True,capture_monotonic_ns=began)
    assert sent[0][0]['capture_monotonic_ns'] == began and sent[0][2] == 130.
    assert parent.packet is None and parent.latest is None and parent.count == 1
    assert data.state.tobytes() == before and parent.failure and not parent.in_rpc
    if decode:
        row, = parent.warm_capture_overrun_records
        assert row['selected_budget_sec'] == 30. and row['accepted'] is False
    with pytest.raises(RuntimeError,match='no retry'):
        parent.update(data,0,35,force=True,capture_monotonic_ns=began)
