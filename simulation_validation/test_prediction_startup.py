from types import SimpleNamespace
import queue

import pytest

from simulation_validation.prediction_process import wait_startup


def constructed_owner(ready_at, *, row=None, exit_code=None):
    now=[0.]
    binding={'fixture':'constructed, not physics qualification'}
    class Responses:
        def get(self, timeout):
            now[0]+=timeout
            if now[0]<ready_at:raise queue.Empty()
            return row if row is not None else dict(kind='ready',binding=binding)
    owner=SimpleNamespace(binding=binding,responses=Responses(),failure=None,
        writer=SimpleNamespace(failure=None),
        process=SimpleNamespace(poll=lambda:exit_code,returncode=exit_code))
    return owner,lambda:now[0],now


@pytest.mark.parametrize('observed_sec',[21.054105981,30.503151746])
def test_observed_loading_fits_bounded_startup_only(observed_sec):
    owner,clock,_=constructed_owner(observed_sec)
    r=wait_startup(owner,clock=clock)
    assert observed_sec<=r['wall_sec']<=observed_sec+.051 and r['timeout_sec']==60.
    assert r['prediction_request_deadline_changed'] is False


def test_missing_readiness_times_out_instead_of_waiting_indefinitely():
    owner,clock,now=constructed_owner(float('inf'))
    with pytest.raises(TimeoutError,match='startup exceeded'):
        wait_startup(owner,clock=clock)
    assert now[0]==60.


@pytest.mark.parametrize('row', [dict(kind='ready',binding={}),dict(kind='failure',error='bad model')])
def test_invalid_binding_or_failure_cannot_start_predictions(row):
    owner,clock,_=constructed_owner(.1,row=row)
    with pytest.raises(ValueError,match='binding mismatch'):
        wait_startup(owner,clock=clock)


def test_early_child_exit_is_reported_without_waiting_full_timeout():
    owner,clock,now=constructed_owner(100.,exit_code=2)
    with pytest.raises(RuntimeError,match='startup failed: 2'):
        wait_startup(owner,clock=clock)
    assert now[0]==0.


def test_late_returned_readiness_cannot_pass():
    owner,clock,now=constructed_owner(0.)
    def late_get(timeout):
        now[0]=61.
        return dict(kind='ready',binding=owner.binding)
    owner.responses.get=late_get
    with pytest.raises(TimeoutError,match='after startup deadline'):
        wait_startup(owner,clock=clock)
