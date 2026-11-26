"""Constructed lifecycle status tests, not live Windows/CUDA evidence."""
import pytest
from simulation_validation.gpu_session_service import worker_is_fresh


@pytest.mark.parametrize('state,pid',[('inactive','0'),('failed','0'),('deactivating','42'),('active','0')])
def test_stopped_broker_overrides_recent_ready_file(state,pid):
    worker=dict(session_id='current',status='ready',received_monotonic_ns=100)
    assert not worker_is_fresh(dict(ActiveState=state,MainPID=pid),worker,dict(session_id='current'),101)


def test_live_worker_must_be_current_and_within_original_six_second_window():
    broker=dict(ActiveState='active',MainPID='42');activation=dict(session_id='current')
    worker=dict(session_id='current',status='ready',received_monotonic_ns=100)
    assert worker_is_fresh(broker,worker,activation,101)
    assert not worker_is_fresh(broker,dict(worker,session_id='previous'),activation,101)
    assert not worker_is_fresh(broker,worker,activation,6_000_000_100)
    assert not worker_is_fresh(broker,worker,activation,99)
