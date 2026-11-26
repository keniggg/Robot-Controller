"""Constructed scheduling tests; no physical or grasp success claims."""
from copy import deepcopy
from types import SimpleNamespace as NS
import json
import time
import pytest
from simulation_validation.prediction_budget_stop import exhausted_budget, wrap_search, install


def node():
    return NS(_mode_selection=dict(mode='unknown', generation=7), _stream_generation=3,
        _near_field_phase_id=2, _direct_strategy_selected=lambda:False,
        near_field_planning_active=True, mujoco_config=dict(enabled=True, execution_gate_enabled=True),
        mujoco_selection_max_candidates=12, mujoco_selection_time_budget_sec=80.,
        _direct_simulation_budget=dict(token=(7,3,2), count=2, started=100.))


def test_original_deadline_boundary_and_same_owner_are_preserved():
    n=node();before=deepcopy(n._direct_simulation_budget)
    assert exhausted_budget(n,179.999999) is None
    assert exhausted_budget(n,180.)['reason']=='wall_budget'
    assert n._direct_simulation_budget==before
    n._near_field_phase_id+=1
    assert exhausted_budget(n,200.) is None


def test_candidate_limit_and_disabled_configuration():
    n=node();n._direct_simulation_budget['count']=12
    assert exhausted_budget(n,101.)['reason']=='candidate_limit'
    n.mujoco_config['execution_gate_enabled']=False
    assert exhausted_budget(n,200.) is None


def test_original_checker_is_retained_and_tail_is_never_classified():
    n=node();events=[];calls=[];now=[101.]
    def check(candidate):calls.append(candidate);return 'original measured verdict'
    wrapped=wrap_search(n,lambda *a,**kw:(check,lambda:True),events.append,lambda:now[0])
    checker,continuation=wrapped('original prepared input')
    assert checker is check and continuation() is True
    assert checker('candidate1')=='original measured verdict'
    now[0]=181.
    assert continuation() is False and continuation() is False
    assert calls==['candidate1'] and len(events)==1
    assert events[0]['unchecked_tail_classification']=='not_evaluated'
    assert not events[0]['complete_contact_failure_claimed']


def test_original_stop_cannot_be_reopened_and_disabled_install_is_inert(tmp_path):
    n=node();events=[]
    _,continuation=wrap_search(n,lambda:(None,lambda:False),events.append,lambda:101.)()
    assert not continuation() and not events
    install(n,tmp_path/'absent')()
    assert not (tmp_path/'absent').exists()


def test_nonfinite_budget_never_allows_a_new_check():
    with pytest.raises(ValueError):exhausted_budget(node(),float('nan'))


def test_installed_stop_uses_original_budget_source_clock_despite_real_startup_elapsed(tmp_path):
    from simulation_validation.async_transport import AsyncTransport
    epoch=1_794_411_764_428_249_199
    bus=AsyncTransport({},epoch,task_clock_binding=dict(source_epoch_ns=epoch,
        monotonic_origin_ns=20_000_000_000),task_clock_output=tmp_path/'clock').install()
    n=node();n._direct_simulation_budget['started']=bus.task_clock.monotonic()
    n._direct_near_field_comparison_search=lambda:(None,lambda:True)
    original=n._direct_near_field_comparison_search;restore=None
    try:
        # The two domains reproduce the observed premature host-clock stop.
        assert exhausted_budget(n,time.monotonic()) is not None
        restore=install(n,tmp_path/'stop',enabled=True,clock=bus.task_clock.monotonic,
                        clock_domain='actual_physics_source')
        _,continuation=n._direct_near_field_comparison_search()
        time.sleep(.03);assert continuation() and bus.now_ns==epoch
        bus.advance(epoch+79_998_000_000);assert continuation()
        bus.advance(epoch+80_000_000_000);assert not continuation()
        assert not continuation()
        rows=[json.loads(s) for s in (tmp_path/'stop/events.jsonl').read_text().splitlines()]
        assert len(rows)==1 and rows[0]['budget_clock']=='actual_physics_source'
        assert rows[0]['elapsed_budget_sec']==80.
        assert n._direct_simulation_budget['started']==20.
    finally:
        if restore:restore()
        bus.close()
    assert n._direct_near_field_comparison_search is original


def test_installed_default_preserves_real_clock_and_candidate_limit(tmp_path):
    n=node();n._direct_simulation_budget['started']=time.monotonic()
    n._direct_near_field_comparison_search=lambda:(None,lambda:True)
    restore=install(n,tmp_path/'stop',enabled=True)
    try:
        _,continuation=n._direct_near_field_comparison_search();assert continuation()
        n._direct_simulation_budget['count']=12;assert not continuation()
        row=json.loads((tmp_path/'stop/events.jsonl').read_text())
        assert row['budget_clock']=='host_monotonic' and row['reason']=='candidate_limit'
    finally:restore()


@pytest.mark.parametrize('domain,clock',[('unknown',time.monotonic),('actual_physics_source',None)])
def test_invalid_clock_contract_rejected_before_installation(tmp_path,domain,clock):
    with pytest.raises(ValueError):install(node(),tmp_path/'invalid',enabled=True,
                                          clock=clock,clock_domain=domain)
    assert not (tmp_path/'invalid').exists()
