"""Horizon/deadline regressions; constructed evidence has no physical authority."""
from copy import deepcopy
from types import SimpleNamespace as NS
import time

import pytest

from simulation_validation.a_twin_evaluator import _Rollout, PredictionStop
from simulation_validation.closure_horizon import derive, validate
from simulation_validation.test_closure_phase import response, validate as validate_response


def test_long_original_speed_path_has_finite_budget_beyond_120_seconds():
    h=derive(.002,[1.,147.673991363,2.1,3.2],400)
    assert h['total_steps']==500+73837+1050+1600+800
    assert h['required_simulation_time_sec']>150.
    assert validate(h,actual_steps=h['total_steps'],
        simulation_time_sec=h['total_steps']*.002,close_samples=400)


@pytest.mark.parametrize('field',['extra_step','missing_step','clock','duration','stage','closure_count','budget'])
def test_success_requires_exact_complete_trajectory_budget(field):
    h=derive(.002,[1.,147.673991363,2.1,3.2],400)
    count=h['total_steps'];seconds=count*.002;close=400
    if field=='extra_step':count+=1
    elif field=='missing_step':count-=1
    elif field=='clock':seconds+=.002
    elif field=='duration':h['segments'][1]['duration_sec']+=.1
    elif field=='stage':h['segments'][2]['name']='lift'
    elif field=='closure_count':close=401
    elif field=='budget':h['total_steps']+=1
    with pytest.raises(ValueError):validate(h,actual_steps=count,simulation_time_sec=seconds,close_samples=close)


@pytest.mark.parametrize('duration',[0.,-1.,float('nan'),float('inf'),True])
def test_invalid_horizon_cannot_authorize_physics(duration):
    with pytest.raises(ValueError):derive(.002,[1.,duration,1.,1.],400)


def rollout(*,derived=True):
    r=object.__new__(_Rollout)
    r.trajectory_horizon=derived;r.simulation_horizon=derive(.002,[1.,147.673991363,2.1,3.2],400)
    r.steps=65000;r.d=NS(time=130.);r.deadline=time.monotonic()+40.;r.cancel_requested=None
    return r


def test_derived_horizon_keeps_legacy_bound_and_wall_cancel_checks_separate():
    r=rollout();r.check_time()
    legacy=rollout(derived=False)
    with pytest.raises(PredictionStop,match='120 second'):legacy.check_time()
    r.deadline=time.monotonic()-1.
    with pytest.raises(PredictionStop,match='wall budget'):r.check_time()
    r.deadline=time.monotonic()+40.;r.cancel_requested=lambda:True
    with pytest.raises(PredictionStop,match='shutdown cancelled'):r.check_time()


def test_no_extra_physics_after_last_derived_step():
    r=rollout();r.steps=r.simulation_horizon['total_steps'];r.np=None;r.m=None
    # The budget check precedes access to the controller/model or mj_step.
    with pytest.raises(PredictionStop,match='no remaining'):r.advance(None,'closing')
    r.steps+=1
    with pytest.raises(PredictionStop,match='step budget exceeded'):r.check_time()


def test_response_accepts_long_complete_phase_only_with_bound_budget():
    r=response();h=derive(.002,[1.,147.673991363,2.1,3.2],400)
    r['physics'].update(simulation_horizon=h,prediction_mj_step_calls=h['total_steps'],
        simulation_time_sec=h['required_simulation_time_sec'])
    assert validate_response(r).ok
    for field in ('simulation_horizon','prediction_mj_step_calls'):
        invalid=deepcopy(r);invalid['physics'].pop(field)
        assert not validate_response(invalid).ok
    r['wall_sec']=40.001
    assert not validate_response(r).ok
