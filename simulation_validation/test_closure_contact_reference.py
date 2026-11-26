"""Budget/provenance rejection tests. Constructed rows have no motion authority."""
from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from .closure_horizon import derive
from .closure_contact_reference import Horizon, ORDER, CONTACTS, HOLDS, POLICY, validate, rollout_class
from .a_twin_evaluator import _Rollout, PredictionStop


def evidence():
    return dict(nominal={'test':'no authority'}, command={'test':'no authority'},
                stable_capture=dict(original_bounded_sampler=dict(passed=True,
                    original_function_code_reused=True, original_stationary_guard_unchanged=True,
                    simulation_wait_sec=.35)),
                path_checks=dict(failure=None, dynamic_state_mutated=False),
                source_derivation=dict(nominal_times_and_derivatives_preserved=True))


def complete():
    c=Horizon(derive(.002,[1.,150.,1.,2.],400),4000)
    for name in ORDER:
        if name in CONTACTS:c.bind(name,501 if name=='approach' else 1001,evidence())
        c.before(name);row=c.rows[c.index]
        count=175 if name in HOLDS else row['limit_steps']
        # Constructed evidence only; no simulated samples are claimed.
        row['completed_steps']=count
    return c.report()


def check(h):
    return validate(h,actual_steps=h['completed_steps'],simulation_time_sec=h['completed_steps']*.002,
                    close_samples=400,maximum_contact_samples=4000,check_references=False)


def test_actual_variable_wait_counts_and_generated_paths_reconstruct():
    h=complete();assert check(h)
    assert h['completed_steps']==500+75000+350+501+1001+800
    assert h['total_steps']>h['completed_steps']


@pytest.mark.parametrize('failure',['missing_phase','reordered','extra_step','missing_close',
    'changed_limit','changed_nominal_duration','missing_binding','not_stationary','sampler_replaced',
    'hold_too_long','changed_derivatives','scratch_leak','collision','wrong_policy'])
def test_corrupt_or_incomplete_evidence_rejects(failure):
    h=complete();rows=h['segments'];contact=rows[3]
    if failure=='missing_phase':rows.pop(2)
    elif failure=='reordered':rows[2],rows[3]=rows[3],rows[2]
    elif failure=='extra_step':h['completed_steps']+=1
    elif failure=='missing_close':rows[-1]['completed_steps']-=1
    elif failure=='changed_limit':rows[1]['limit_steps']+=1
    elif failure=='changed_nominal_duration':h['nominal_horizon']['segments'][1]['duration_sec']+=1
    elif failure=='missing_binding':contact.pop('reference')
    elif failure=='not_stationary':contact['reference']['stable_capture']['original_bounded_sampler']['passed']=False
    elif failure=='sampler_replaced':contact['reference']['stable_capture']['original_bounded_sampler']['original_function_code_reused']=False
    elif failure=='hold_too_long':rows[2]['completed_steps']=1001
    elif failure=='changed_derivatives':contact['reference']['source_derivation']['nominal_times_and_derivatives_preserved']=False
    elif failure=='scratch_leak':contact['reference']['path_checks']['dynamic_state_mutated']=True
    elif failure=='collision':contact['reference']['path_checks']['failure']={'code':'MUJOCO_COLLISION'}
    elif failure=='wrong_policy':h['policy']='unreviewed'
    with pytest.raises((ValueError,KeyError)):check(h)


@pytest.mark.parametrize('count',[0,4001,True,1.5,None])
def test_unbounded_or_nonintegral_generated_reference_rejects(count):
    c=Horizon(derive(.002,[1.,2.,1.,2.],400),4000)
    with pytest.raises(ValueError):c.bind('approach',count,evidence())


def test_order_and_budget_reject_before_another_physical_sample():
    c=Horizon(derive(.002,[.002,.002,.002,.002],1),4000)
    with pytest.raises(ValueError):c.before('pregrasp')
    c.before('opening');c.consumed('opening')
    with pytest.raises(ValueError):c.before('opening')
    c.before('pregrasp');c.consumed('pregrasp')
    c.before('approach_reference_hold');c.consumed('approach_reference_hold')
    with pytest.raises(ValueError):c.before('approach')


def test_rejecting_real_sample_remains_in_budget_evidence(monkeypatch):
    cls=rollout_class();r=object.__new__(cls)
    r.contact_counter=Horizon(derive(.002,[.002,.002,.002,.002],1),4000)
    r.simulation_horizon=r.contact_counter.report();r.steps=0
    def rejected(self,targets,phase,**kwargs):
        self.steps+=1
        raise PredictionStop('MUJOCO_COLLISION','actual rejected contact')
    monkeypatch.setattr(_Rollout,'advance',rejected)
    with pytest.raises(PredictionStop):r.advance(None,'opening')
    assert r.steps==r.simulation_horizon['completed_steps']==1
    with pytest.raises(ValueError):r.advance(None,'opening')
    assert r.steps==1


def test_failure_before_step_does_not_invent_a_physical_sample(monkeypatch):
    cls=rollout_class();r=object.__new__(cls)
    r.contact_counter=Horizon(derive(.002,[.002,.002,.002,.002],1),4000)
    r.simulation_horizon=r.contact_counter.report();r.steps=0
    def rejected(*args,**kwargs):raise PredictionStop('A_TWIN_CONTROL_LIMIT','no step')
    monkeypatch.setattr(_Rollout,'advance',rejected)
    with pytest.raises(PredictionStop):r.advance(None,'opening')
    assert r.steps==r.simulation_horizon['completed_steps']==0
