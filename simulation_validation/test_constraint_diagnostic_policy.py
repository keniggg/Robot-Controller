"""Extra diagnostic retention contracts; no physics acceptance by mocks."""
from types import SimpleNamespace as NS
import pytest
from simulation_validation.a_twin_evaluator import _Rollout


def owner(policy):
    r=object.__new__(_Rollout)
    r.constraint_diagnostics_policy=policy;r.last_constraint_step=0;r.last_constraint_phase=None
    r.steps=0;r.phase='initial';r.last=None;r.trace=None;r.constraint_trace=None;r.display=None
    rows=[]
    def record():
        rows.append((r.steps,r.phase));r.last_constraint_step=r.steps;r.last_constraint_phase=r.phase
    r.record_constraint_diagnostics=record
    return r,rows


@pytest.mark.parametrize('policy,expected',[
    ('all_steps',[(1,'opening'),(2,'opening'),(3,'pregrasp'),(4,'pregrasp')]),
    ('phase_and_terminal',[(1,'opening'),(3,'pregrasp'),(4,'pregrasp')])])
def test_phase_transitions_and_terminal_measurement_retained(policy,expected):
    r,rows=owner(policy)
    for step,phase in [(1,'opening'),(2,'opening'),(3,'pregrasp'),(4,'pregrasp')]:
        r.steps=step;r.phase=phase;r.d=NS(time=step*.002)
        r.record_step_constraint_diagnostics();r.last={'simulation_time_sec':r.d.time}
    r.close();r.close()
    assert rows==expected


def test_missing_current_measurement_cannot_be_labelled_terminal_state():
    r,rows=owner('phase_and_terminal');r.steps=1;r.phase='grasp';r.d=NS(time=.002)
    r.record_step_constraint_diagnostics();r.last={'simulation_time_sec':.002}
    r.steps=2;r.d.time=.004  # Later numeric failure occurred before measurement.
    r.close()
    assert rows==[(1,'grasp')]


def test_unselected_legacy_diagnostics_still_capture_every_step():
    r,rows=owner('all_steps');del r.constraint_diagnostics_policy
    for n in range(1,4):r.steps=n;r.record_step_constraint_diagnostics()
    assert rows==[(1,'initial'),(2,'initial'),(3,'initial')]
