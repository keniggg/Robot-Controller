"""Constructed scope and original-error accounting checks; no task acceptance."""
from types import SimpleNamespace as NS
import pytest
from simulation_validation.closure_finger_tracking import (
    STRICT, POLICY, LIMIT_M, Tracking, validate_scope,
)


def scope(**changes):
    values = dict(closure_finger_tracking_policy=POLICY, closure_phase_study=True,
        closure_phase_qualification='qualified.json', virtual_execution=True,
        task_clock='physics', rounds=1, qualify_stability=True,
        production_graph_config='graph.json')
    values.update(changes)
    return NS(**values)


def test_default_remains_strict_without_new_scope_requirements():
    assert validate_scope(NS()) == STRICT
    assert validate_scope(scope(closure_finger_tracking_policy=STRICT,
        closure_phase_study=False, task_clock='wall')) == STRICT
    assert validate_scope(scope()) == POLICY


@pytest.mark.parametrize('field,value', [
    ('closure_finger_tracking_policy', 'unreviewed'), ('closure_phase_study', False),
    ('closure_phase_study', 1), ('closure_phase_qualification', None),
    ('virtual_execution', False), ('task_clock', 'wall'), ('rounds', 2),
    ('rounds', True), ('qualify_stability', False), ('production_graph_config', None),
    ('audit_only', True), ('trajectory_component', 'x'), ('motion_stage', 'x'),
    ('initial_checkpoint', 'x'),
    ('main_motion_speed_component', 'x'),
])
def test_policy_scope_rejects(field, value):
    with pytest.raises(ValueError):
        validate_scope(scope(**{field: value}))


@pytest.mark.parametrize('phase,measurement_only', [
    ('COMPLIANT_CLOSE', True), ('HOLDING', True), ('MOVE_PREGRASP', False),
    ('APPROACH_TARGET', False), ('LIFT_OBJECT', False), ('gravity_hold', False),
    ('HOLDING_forged_suffix', False),
])
def test_only_literal_close_phases_change_finger_predicate_use(phase, measurement_only):
    t = Tracking(timestep_sec=.002)
    row = t.observe(step=1, simulation_time_sec=.002, phase=phase, error_m=.001060318)
    assert row['error_m'] == .001060318 and row['original_limit_m'] == LIMIT_M
    assert row['strict_predicate_exceeded'] is True
    assert row['measurement_only'] is measurement_only
    assert row['applied_finger_stop'] is (not measurement_only)
    assert t.strict_passed is False


def test_exact_threshold_and_first_peak_counts_are_not_relabelled():
    t = Tracking(timestep_sec=.002)
    for step, error in enumerate([.001, .0011, .002, .0001], 1):
        t.observe(step=step, simulation_time_sec=step * .002,
            phase='COMPLIANT_CLOSE' if step <= 3 else 'HOLDING', error_m=error)
    r = t.report(physical_steps=4, world_checked_steps=4, world_closing_steps=4)
    assert r['checked_steps'] == r['closing_steps'] == 4
    assert r['complete_physical_row_coverage'] and r['world_count_agreement']
    assert r['strict_exceeding_steps'] == r['measurement_only_exceeding_steps'] == 2
    assert r['first_crossing']['physical_step'] == 2
    assert r['peak_error_sample']['physical_step'] == 3
    assert r['counterfactual_strict_finger_predicate_passed'] is False
    assert r['stability_qualification_eligible'] is False
    assert r['contact_verified'] is r['endpoint_issued'] is False
    assert r['simulation_phase_success'] is r['full_task_success'] is None


def test_coverage_cannot_be_invented_from_endpoint_or_totals():
    t = Tracking(timestep_sec=.002)
    t.observe(step=1, simulation_time_sec=.002, phase='COMPLIANT_CLOSE', error_m=.002)
    r = t.report(physical_steps=2, world_checked_steps=1, world_closing_steps=0)
    assert not r['complete_physical_row_coverage'] and not r['world_count_agreement']
    assert not r['endpoint_issued']
    assert r['counterfactual_strict_finger_predicate_passed'] is False
    assert r['stability_qualification_eligible'] is False


@pytest.mark.parametrize('observed,physical', [(0,0),(0,1),(1,2)])
def test_unknown_unobserved_rows_do_not_acquire_strict_qualification(observed,physical):
    t = Tracking(timestep_sec=.002)
    for step in range(1,observed+1):
        t.observe(step=step,simulation_time_sec=step*.002,phase='COMPLIANT_CLOSE',error_m=.0001)
    r = t.report(physical_steps=physical,world_checked_steps=observed,world_closing_steps=observed)
    assert r['observed_finger_predicate_passed'] is True
    assert r['counterfactual_strict_finger_predicate_passed'] is None
    assert r['stability_qualification_eligible'] is False


@pytest.mark.parametrize('changes', [
    {'step': 2}, {'step': True}, {'simulation_time_sec': .004},
    {'simulation_time_sec': float('nan')}, {'error_m': float('nan')},
    {'error_m': float('inf')}, {'error_m': -1.}, {'error_m': True}, {'phase': ''},
])
def test_invalid_measurements_rejected(changes):
    row = dict(step=1, simulation_time_sec=.002, phase='COMPLIANT_CLOSE', error_m=.001)
    row.update(changes)
    with pytest.raises(ValueError):
        Tracking(timestep_sec=.002).observe(**row)


def test_criterion_cannot_be_raised_through_helper():
    with pytest.raises(ValueError):
        Tracking(timestep_sec=.002, limit_m=.002)
