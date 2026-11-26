"""MOCK admission boundaries plus the real frozen lateral proposal contract.

These are isolated unit tests. Mock RPC success is not continuous-trajectory,
MuJoCo, grasp, or complete-task evidence. The parent schedules all execution.
"""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
import pytest

from simulation_validation import initial_contact_variant as variant


TESTS = variant.WORKSPACE/'src/alicia_flexible_grasp_supervisor/tests'


def fixture(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(TESTS))
    from test_contact_height_window_proposals import fixture as original_fixture, remote
    node, plan, prepared, runtime, good, bad, calls, clock, geometry = original_fixture()
    registered_reference = {name: deepcopy(getattr(plan, name)) for name in
        variant.REGISTRATION_ZERO_FIELDS+('refinement_status', 'refinement_source_clipped')}
    plan.refinement_status = 'NOT_EVALUATED'
    for name in variant.REGISTRATION_ZERO_FIELDS:
        setattr(plan, name, 0)
    plan.refinement_source_clipped = False
    plan.plan_id = remote.compute_plan_id(plan)
    prepared.ticket = NS(request_id=40, generation=9, target_epoch=1)
    prepared.near_field = True
    prepared.near_field_phase_id = 7
    prepared.near_field_phase_deadline_sec = 123.
    prepared.request_invalidation_generation = 2
    node._observe_return_phase = 'initial_contact'
    node._observe_return_selected = lambda: True
    node._multiview_surface_audit = lambda: dict(
        evidence_kind='current_view_only', cross_view_registration_performed=False)
    node._require_current_contact_precheck_phase = mock.Mock()
    node._latest_registration_evidence = None

    def proposal(source, failure, frozen, parameters):
        normal = np.asarray(frozen['support_normal_base'])
        delta = np.array([.0003, .0001, 0.])
        delta -= normal*(normal @ delta)
        target = frozen['planned_T_base_tool0'].copy()
        target[:3, 3] += delta
        return target, dict(proposed=True, normal_translation_m=0.,
            translation_base_m=delta.tolist(), policy='explicit_mock_placement_provider',
            motion_authorized=False, path_verified=False)
    node._contact_lateral_window_proposal = mock.Mock(side_effect=proposal)

    def strict(candidate, stages, p, state, operation, deadline_sec):
        calls.append((deepcopy(candidate), operation, deadline_sec))
        assert p is prepared and deadline_sec == 123.
        assert [name for name, _ in stages] == ['pregrasp', 'approach', 'grasp', 'lift']
        assert [pose.pose for _, pose in stages] == candidate.poses
        passed = operation == variant.OPERATION
        evidence = dict(success=passed, failed_stage='grasp', reason=bad.reason,
            failure_code=bad.failure_code, plan_id=candidate.plan_id,
            scope='read_only_candidate_constant_bias_prediction', execution_authorized=False,
            contact_terminal_failure=dict(schema_version=1, mocked=True))
        state['contact_sequence_precheck'] = evidence
        if not passed:
            state['validated_contact_precheck_failure'] = deepcopy(evidence)
            state['validated_contact_precheck_plan_id'] = candidate.plan_id
        return (good if passed else bad), {}
    node._final_contact_sequence_evaluation = strict
    monkeypatch.setattr(variant, 'bound_output', lambda: tmp_path)
    output = tmp_path/'variant'
    restore = variant.install(node, output, enabled=True)
    return NS(node=node, plan=plan, prepared=prepared, runtime=runtime, good=good,
        bad=bad, calls=calls, clock=clock, geometry=geometry, output=output,
        restore=restore, remote=remote, registered_reference=registered_reference)


def test_default_install_is_completely_inert(tmp_path, monkeypatch):
    node = NS()
    monkeypatch.setattr(variant, 'bound_output', lambda: pytest.fail('disabled checked isolation'))
    variant.install(node, tmp_path/'absent')()
    assert vars(node) == {} and not (tmp_path/'absent').exists()


def test_enabled_install_requires_bound_output_before_touching_node(tmp_path, monkeypatch):
    def denied():
        raise RuntimeError('private kernel isolation required')
    monkeypatch.setattr(variant, 'bound_output', denied)
    node = NS()
    with pytest.raises(RuntimeError, match='private kernel'):
        variant.install(node, tmp_path/'absent', enabled=True)
    assert vars(node) == {} and not (tmp_path/'absent').exists()


def test_initial_view_candidate_keeps_source_and_rebuilds_all_original_gates(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    original = deepcopy(f.plan)
    sequence, result, _ = f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    assert result.reachable and len(f.calls) == 2
    assert [call[1] for call in f.calls] == ['final_registered_strict_sequence', variant.OPERATION]
    audit = f.runtime['isolated_initial_contact_variant']
    assert audit['accepted'] and audit['source_fields_unchanged']
    assert audit['geometry_gate']['ok'] and audit['contact_height_margin']['ok']
    assert audit['admission_index'] == 1 and not audit['geometry_recipe_revalidation']
    assert audit['strict_result_reused'] is False and audit['execution_authorized'] is False
    variant._invariants(f.plan, original, audit['placement']['translation_base_m'])
    assert f.plan.object_geometry == original.object_geometry
    assert f.plan.header == original.header and f.plan.refinement_status == 'NOT_EVALUATED'
    assert all(getattr(f.plan, key) == 0 for key in variant.REGISTRATION_ZERO_FIELDS)
    assert f.plan.plan_id != original.plan_id
    assert f.plan.plan_id == f.remote.compute_plan_id(f.plan) == f.runtime['final_strict_plan_id']
    assert f.plan.contact_geometry_evidence != original.contact_geometry_evidence
    assert sequence.grasp.pose == f.plan.poses[2]
    assert f.node._registered_sequence_geometry_gate.call_count == 1
    assert f.node._reject_inevitable_contact_goal.call_count == 2
    assert all(call[2] == 123. for call in f.calls)
    stored = json.loads((f.output/'000001.json').read_text())
    assert stored['source_wire_sha256'] == f.remote.wire_digest(original)
    assert stored['registration_forged'] is False and stored['bias_modified'] is False
    config = json.loads((f.output/'configuration.json').read_text())
    assert config['mandatory_twin_unchanged'] and not config['validation_order_changed']
    assert len(config['sources']['production']) == 8
    f.restore()
    assert '_contact_height_window_retry' not in vars(f.node)


def test_same_source_publication_is_one_recipe_and_fresh_full_admission(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    source = deepcopy(f.plan)
    f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    published = deepcopy(source)
    f.node._strict_check_final_near_field_plan(published, f.prepared, f.runtime)
    assert published == f.plan and len(f.calls) == 4
    assert [call[1] for call in f.calls] == ['final_registered_strict_sequence', variant.OPERATION]*2
    assert f.node._contact_lateral_window_proposal.call_count == 1
    assert f.node._registered_sequence_geometry_gate.call_count == 2
    audit = f.runtime['isolated_initial_contact_variant']
    assert audit['admission_index'] == 2 and audit['geometry_recipe_revalidation']
    third = deepcopy(source)
    with pytest.raises(f.remote.CandidateContractError):
        f.node._strict_check_final_near_field_plan(third, f.prepared, f.runtime)
    assert third == source and len(f.calls) == 5
    assert f.runtime['isolated_initial_contact_variant']['reason'].startswith('single request recipe')


def test_other_source_candidate_cannot_expand_one_request_quota(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    source = deepcopy(f.plan)
    f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    source.poses[0].position.z += .001
    source.plan_id = f.remote.compute_plan_id(source)
    with pytest.raises(f.remote.CandidateContractError):
        f.node._strict_check_final_near_field_plan(source, f.prepared, f.runtime)
    assert f.node._contact_lateral_window_proposal.call_count == 1
    assert f.node._registered_sequence_geometry_gate.call_count == 1


@pytest.mark.parametrize('fault', ['registered', 'registration_numeric', 'registration_object',
    'source', 'phase', 'history', 'unvalidated', 'terminal_missing', 'wrong_plan', 'wrong_reason', 'wrong_hash'])
def test_only_original_initial_view_authenticated_failure_can_propose(tmp_path, monkeypatch, fault):
    f = fixture(tmp_path, monkeypatch)
    sequence = f.node._rich_plan_execution_sequence(f.plan)
    stages = tuple((name, getattr(sequence, name)) for name in ('pregrasp', 'approach', 'grasp', 'lift'))
    f.node._final_contact_sequence_evaluation(f.plan, stages, f.prepared, f.runtime,
        'final_registered_strict_sequence', deadline_sec=123.)
    if fault == 'registered':
        # Keep the original registered branch ineligible by source; this test
        # verifies the isolated branch never treats VALID_3D as an initial view.
        f.plan.refinement_status = 'VALID_3D'
        f.runtime['scored_candidate'].stable_candidate.candidate_source = 'unsupported'
    elif fault == 'registration_numeric': f.plan.refinement_translation_m = .001
    elif fault == 'registration_object': f.node._latest_registration_evidence = object()
    elif fault == 'source': f.runtime['scored_candidate'].stable_candidate.candidate_source = 'graspnet'
    elif fault == 'phase': f.node._observe_return_phase = 'returned_contact'
    elif fault == 'history': f.node._multiview_surface_audit = lambda: dict(evidence_kind='registered')
    elif fault == 'unvalidated': f.runtime.pop('validated_contact_precheck_failure')
    elif fault == 'terminal_missing': f.runtime['contact_sequence_precheck'].pop('contact_terminal_failure')
    elif fault == 'wrong_plan': f.runtime['contact_sequence_precheck']['plan_id'] = 'other'
    elif fault == 'wrong_reason': f.runtime['contact_sequence_precheck']['reason'] = 'nominal continuous geometry: target OBB collision at 1-end'
    elif fault == 'wrong_hash': f.plan.plan_id = 'altered'
    before = deepcopy(f.plan)
    assert f.node._contact_height_window_retry(f.plan, f.prepared, f.runtime, f.bad, 123.) is None
    assert f.plan == before
    f.node._contact_lateral_window_proposal.assert_not_called()
    f.node._registered_sequence_geometry_gate.assert_not_called()


@pytest.mark.parametrize('fault', ['geometry', 'evidence', 'center_mutation', 'strict',
    'incomplete_success', 'necessary', 'expired_after_check'])
def test_failed_fresh_gate_preserves_original_plan_and_never_retries(tmp_path, monkeypatch, fault):
    f = fixture(tmp_path, monkeypatch)
    source = deepcopy(f.plan)
    if fault == 'geometry':
        gate = f.node._registered_sequence_geometry_gate.side_effect
        f.node._registered_sequence_geometry_gate.side_effect = lambda *a: replace(gate(*a), ok=False)
    elif fault == 'evidence':
        f.node._freeze_final_contact_evidence = lambda p, r: setattr(p, 'contact_geometry_evidence', 'invalid')
    elif fault == 'center_mutation':
        gate = f.node._registered_sequence_geometry_gate.side_effect
        def changed(candidate, *args):
            candidate.object_geometry.pose_base.position.x += .001
            return gate(candidate, *args)
        f.node._registered_sequence_geometry_gate.side_effect = changed
    elif fault == 'necessary':
        def necessary(plan, state, operation):
            if operation == variant.OPERATION:
                raise f.remote.CandidateContractError('CONTACT_SEQUENCE_PRECHECK_FAILED', 'real overlap')
        f.node._reject_inevitable_contact_goal.side_effect = necessary
    else:
        original = f.node._final_contact_sequence_evaluation
        def strict(*args, **kwargs):
            result, metrics = original(*args, **kwargs)
            if args[4] == variant.OPERATION:
                if fault == 'strict': result = f.bad
                elif fault == 'incomplete_success': result = replace(result, collision_free=None)
                elif fault == 'expired_after_check': f.clock[0] = 124.
            return result, metrics
        f.node._final_contact_sequence_evaluation = strict
    with pytest.raises(f.remote.CandidateContractError):
        f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    assert f.plan == source and 'final_strict_plan_id' not in f.runtime
    assert not f.runtime['isolated_initial_contact_variant']['accepted']
    assert f.node._contact_lateral_window_proposal.call_count == 1
    if fault != 'expired_after_check':
        with pytest.raises(f.remote.CandidateContractError):
            f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
        assert f.node._contact_lateral_window_proposal.call_count == 1


def test_phase_cancellation_propagates_the_original_exception_object(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    cancelled = f.remote.StreamResultCancelled('phase revoked')
    f.node._require_current_contact_precheck_phase.side_effect = cancelled
    with pytest.raises(type(cancelled)) as caught:
        f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    assert caught.value is cancelled and len(f.calls) == 1
    f.node._contact_lateral_window_proposal.assert_not_called()


def test_original_success_never_enters_variant(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    f.node._final_contact_sequence_evaluation = mock.Mock(return_value=(f.good, {}))
    original = deepcopy(f.plan)
    f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    assert f.plan == original
    assert not list(f.output.glob('[0-9]*.json'))
    f.node._contact_lateral_window_proposal.assert_not_called()


def test_original_registered_retry_remains_authoritative(tmp_path, monkeypatch):
    f = fixture(tmp_path, monkeypatch)
    # Restore the complete original MOCK registration fixture; a status marker
    # alone must continue to fail the production plan-integrity validator.
    for name, value in f.registered_reference.items():
        setattr(f.plan, name, deepcopy(value))
    f.plan.plan_id = f.remote.compute_plan_id(f.plan)
    f.node._contact_joint_window_proposal = mock.Mock(return_value=(None, dict(fallback_allowed=True)))
    # The original registered proposal path alone may return this success.
    original = f.node._final_contact_sequence_evaluation
    def strict(*args, **kwargs):
        result, metrics = original(*args, **kwargs)
        return (f.good if args[4] == 'final_registered_height_window_strict_sequence' else result), metrics
    f.node._final_contact_sequence_evaluation = strict
    _, result, _ = f.node._strict_check_final_near_field_plan(f.plan, f.prepared, f.runtime)
    assert result.reachable and f.plan.refinement_status == 'VALID_3D'
    assert not list(f.output.glob('[0-9]*.json'))
    assert 'isolated_initial_contact_variant' not in f.runtime


@pytest.mark.parametrize('index', range(4))
def test_original_lateral_helper_on_frozen_real_wire_is_proposal_only(monkeypatch, index):
    monkeypatch.syspath_prepend(str(TESTS))
    from test_contact_lateral_placement import case
    from alicia_flexible_grasp.grasp.contact_lateral_placement import contact_lateral_placement
    from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix
    _, arguments = case(index)
    original = deepcopy(arguments)
    transform, audit = contact_lateral_placement(**arguments)
    assert transform is not None and arguments == original
    delta = transform[:3, 3]-pose_matrix(arguments['goal_pose'])[:3, 3]
    assert 0. < np.linalg.norm(delta) <= arguments['maximum_translation_m']
    assert abs(np.dot(delta, arguments['support_normal_base'])) < 1e-12
    assert audit['proposed'] and not audit['path_verified'] and not audit['motion_authorized']
    assert not audit['future_following_verified'] and not audit['target_relocated']
