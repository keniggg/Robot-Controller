"""Constructed rendezvous/deadline tests, not physics or CUDA execution."""
import time
from pathlib import Path

import pytest

from simulation_validation.gpu_broker import deadline_budget
from simulation_validation.gpu_registration_dispatch import ready, registration_window
from simulation_validation.evidence import reference
from simulation_validation.gpu_wire import atom


def make_session(tmp_path):
    campaign=tmp_path/'campaign';campaign.mkdir()
    session_dir=campaign/'link';session_dir.mkdir();(session_dir/'experiments').mkdir()
    request=campaign/'pause_request.json'
    atom(request,dict(experiment_root=str(campaign),duration_sec=7200,
        pause_reason='user_requested_2h_deadline',deadline_epoch_sec=10000))
    session=session_dir/'session.json'
    atom(session,dict(schema=1,kind='isolated_simulation_cuda_channel',cpu_fallback=False,
        hardware_connected=False,experiment_root=str(session_dir/'experiments'),pause_request=reference(request)))
    return session,request


def test_service_deadline_can_only_shorten_explicit_user_window(tmp_path):
    session,request=make_session(tmp_path)
    assert deadline_budget(session,6000,request,now=4000)==6000
    assert deadline_budget(session,6000,request,now=5000)==5000
    with pytest.raises(ValueError):deadline_budget(session,6000,request,now=10000)
    with pytest.raises(ValueError):deadline_budget(session,7201,request,now=4000)
    with pytest.raises(ValueError):deadline_budget(session,6000,None,now=4000)


def test_pause_binding_cannot_be_mutated_or_move_to_another_campaign(tmp_path):
    session,request=make_session(tmp_path)
    other=tmp_path/'other.json';other.write_bytes(request.read_bytes())
    with pytest.raises(ValueError):deadline_budget(session,6000,other,now=4000)
    request.write_text('{}')
    with pytest.raises(ValueError):deadline_budget(session,6000,request,now=4000)


def test_old_short_service_default_remains_bounded():
    assert deadline_budget(Path('/unused'),1800)==1800
    for value in (0,-1,1801):
        with pytest.raises(ValueError):deadline_budget(Path('/unused'),value)


def test_registration_requires_fresh_bound_worker_not_viewer_activity():
    session=dict(session_id='gpu-fixture',expected_runtime={'kind':'fixture'})
    status=dict(status='ready',session_id='gpu-fixture',expected_runtime={'kind':'fixture'},received_monotonic_ns=100)
    assert ready(status,session,101)
    assert not ready(status,session,6_000_000_100)
    assert not ready(dict(status,session_id='foreign'),session,101)
    assert not ready(dict(status,status='WAITING_FOR_PHYSICS'),session,101)
    assert not ready(dict(status,expected_runtime={'kind':'CPU'}),session,101)


def normal_session(tmp_path):
    session_path=tmp_path/'session.json';session_path.write_text('{}')
    session=dict(session_id='gpu-new')
    broker=tmp_path/'broker';broker.mkdir()
    report=dict(session_id='gpu-new',started_utc_ns=1000_000_000_000,
        lifetime_sec=1800,explicit_pause_request=None,role='prediction_data_only_not_robot_control')
    path=broker/'ready.json';atom(path,report)
    return session_path,session,path,report


def test_resumed_task_uses_actual_finite_broker_without_new_pause(tmp_path):
    path,session,ready_path,_=normal_session(tmp_path)
    deadline,source=registration_window(path,session,ready_path,now=1100)
    assert deadline==2800
    assert source==dict(broker_ready=reference(ready_path))
    assert 'pause_request' not in session


@pytest.mark.parametrize('now',[999,2710,2801])
def test_registration_rejects_future_or_expired_broker(tmp_path,now):
    path,session,ready_path,_=normal_session(tmp_path)
    with pytest.raises(ValueError):registration_window(path,session,ready_path,now=now)


@pytest.mark.parametrize('change',[dict(session_id='foreign'),dict(lifetime_sec=7200),
    dict(role='viewer'),dict(explicit_pause_request='old')])
def test_registration_rejects_foreign_or_unbounded_ready_record(tmp_path,change):
    path,session,ready_path,report=normal_session(tmp_path)
    atom(ready_path,dict(report,**change))
    with pytest.raises(ValueError):registration_window(path,session,ready_path,now=1100)


def test_registration_does_not_inherit_expired_pause_request(tmp_path):
    path,request=make_session(tmp_path)
    import json
    session=json.loads(path.read_text())
    with pytest.raises(ValueError):registration_window(path,session,now=10001)
