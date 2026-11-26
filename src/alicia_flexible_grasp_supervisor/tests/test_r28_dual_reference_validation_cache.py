"""Immutable proof reuse negatives; synthetic geometry never authorizes hardware."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json

import pytest

from alicia_flexible_grasp.robot import physical_reference_contract as proof
from test_r22_dual_reference_independent import fixture


def clear_cache():
    with proof._VALIDATED_CONTRACTS_LOCK:
        proof._VALIDATED_CONTRACTS.clear()


def shift_last_point(trajectory, delta):
    point = trajectory.points[-1]
    positions = list(point.positions); positions[0] += delta
    point.positions = positions


@pytest.fixture(autouse=True)
def isolated_proof_cache():
    clear_cache()
    yield
    clear_cache()


def invalid_contract(contract, fault):
    if fault in ('wire_trajectory_sha256', 'physical_trajectory_sha256', 'plan_sha256'):
        return replace(contract, **{fault: '0'*64})
    if fault == 'proof_kind':
        return replace(contract, proof_kind='closed_lift')
    if fault == 'model_bias':
        bias = list(contract.following_model.bias_rad); bias[0] += 1e-6
        return replace(contract, following_model=replace(contract.following_model, bias_rad=tuple(bias)))
    if fault == 'model_mutable_vector':
        return replace(contract, following_model=replace(contract.following_model,
            source_sdk_positions_rad=list(contract.following_model.source_sdk_positions_rad)))
    if fault in ('wire_audit_json', 'physical_audit_json'):
        audit = json.loads(getattr(contract, fault))
        audit['following_support']['minimum_support_clearance_lower_bound_m'] = .002999
        return replace(contract, **{fault: proof._json(audit)})
    if fault in ('wire_robot_bytes', 'physical_robot_bytes'):
        plan = contract.wire_plan() if fault == 'wire_robot_bytes' else contract.physical_plan()
        shift_last_point(plan.joint_trajectory, 1e-6)
        return replace(contract, **{fault: proof.message_bytes(plan)})
    if fault in ('wire_reference', 'physical_reference'):
        rows = [list(row) for row in getattr(contract, fault)]
        rows[1][0] = False  # Equal/hash-equal to 0.0, but the original proof rejects it.
        return replace(contract, **{fault: tuple(tuple(row) for row in rows)})
    raise AssertionError(fault)


@pytest.mark.parametrize('fault', [
    'wire_trajectory_sha256', 'physical_trajectory_sha256', 'plan_sha256', 'proof_kind',
    'model_bias', 'model_mutable_vector', 'wire_audit_json', 'physical_audit_json',
    'wire_robot_bytes', 'physical_robot_bytes', 'wire_reference', 'physical_reference',
])
def test_warm_proof_does_not_accept_changed_or_unsafe_contract(fault):
    original = proof.bind_dual_reference(**fixture())
    changed = invalid_contract(original, fault)
    for _ in range(2):
        with pytest.raises(ValueError):
            proof.validate_dual_reference(changed)
    assert proof.validate_dual_reference(original) is original


@pytest.mark.parametrize('domain', ['wire', 'physical'])
@pytest.mark.parametrize('fault', ['position', 'start', 'relative_time'])
def test_optional_current_plan_is_compared_before_reusing_proof(domain, fault):
    contract = proof.bind_dual_reference(**fixture())
    plan = getattr(contract, domain+'_plan')()
    if fault == 'position':
        shift_last_point(plan.joint_trajectory, 1e-6)
    elif fault == 'start':
        plan.joint_trajectory.header.stamp.nsecs += 1
    else:
        plan.joint_trajectory.points[-1].time_from_start.nsecs += 1
    with pytest.raises(ValueError, match='PHYSICAL_PROOF_TRAJECTORY_CHANGED'):
        proof.validate_dual_reference(contract, **{domain+'_plan': plan})


def test_returned_action_messages_never_share_cached_mutable_state():
    contract = proof.bind_dual_reference(**fixture())
    first = contract.action_goal(); expected = proof.message_bytes(first)
    shift_last_point(first.trajectory, .1)
    first.trajectory.header.stamp.nsecs += 1
    first.goal_tolerance[0].position = 0.
    assert proof.message_bytes(contract.action_goal()) == expected
    assert proof.validate_dual_reference(contract) is contract


def test_identical_complete_content_reuses_proof_and_checks_current_plan_bytes(monkeypatch):
    contract = proof.bind_dual_reference(**fixture())
    copied = replace(contract)
    assert copied is not contract
    original_bytes = proof.message_bytes
    serialized = []
    def checked_bytes(message):
        serialized.append(message)
        return original_bytes(message)
    def unexpected_geometry(*args, **kwargs):
        raise AssertionError('unchanged complete content repeated static geometry')
    monkeypatch.setattr(proof, 'message_bytes', checked_bytes)
    monkeypatch.setattr(proof, '_dispatch_geometry', unexpected_geometry)
    for current in (contract, copied, contract):
        wire, physical = current.wire_plan(), current.physical_plan()
        before = len(serialized)
        assert proof.validate_dual_reference(current,
            wire_plan=wire, physical_plan=physical) is current
        assert len(serialized) == before + 2
        assert serialized[-2] is wire and serialized[-1] is physical


def test_forced_frozen_dataclass_mutation_cannot_reuse_prior_success():
    contract = proof.bind_dual_reference(**fixture())
    digest = contract.wire_trajectory_sha256
    object.__setattr__(contract, 'wire_trajectory_sha256', '0'*64)
    with pytest.raises(ValueError):
        proof.validate_dual_reference(contract)
    object.__setattr__(contract, 'wire_trajectory_sha256', digest)
    assert proof.validate_dual_reference(contract) is contract


def test_new_source_binding_requires_both_domains_to_be_checked(monkeypatch):
    contract = proof.bind_dual_reference(**fixture())
    other = replace(contract, following_model=replace(contract.following_model,
        binding_id='independent-other-source-binding'))
    original_dispatch = proof._dispatch_geometry; checked = []
    def dispatch(kind, domain, audit, plan, reference, model):
        checked.append((domain, model.binding_id))
        return original_dispatch(kind, domain, audit, plan, reference, model)
    monkeypatch.setattr(proof, '_dispatch_geometry', dispatch)
    assert proof.validate_dual_reference(other) is other
    assert checked == [('wire', other.following_model.binding_id),
                       ('physical', other.following_model.binding_id)]


@pytest.mark.parametrize('value', [-0.0, 0])
def test_numeric_equality_does_not_reuse_a_different_reference_encoding(monkeypatch, value):
    contract = proof.bind_dual_reference(**fixture())
    rows = [list(row) for row in contract.wire_reference]; rows[1][0] = value
    other = replace(contract, wire_reference=tuple(tuple(row) for row in rows))
    assert other.wire_reference == contract.wire_reference
    original_dispatch = proof._dispatch_geometry; domains = []
    def dispatch(*args):
        domains.append(args[1]); return original_dispatch(*args)
    monkeypatch.setattr(proof, '_dispatch_geometry', dispatch)
    assert proof.validate_dual_reference(other) is other
    assert domains == ['wire', 'physical']


def test_noncanonical_string_subclass_keeps_original_cold_validation(monkeypatch):
    class Text(str):
        pass
    contract = proof.bind_dual_reference(**fixture())
    other = replace(contract, wire_audit_json=Text(contract.wire_audit_json))
    original_dispatch = proof._dispatch_geometry; domains = []
    def dispatch(*args):
        domains.append(args[1]); return original_dispatch(*args)
    monkeypatch.setattr(proof, '_dispatch_geometry', dispatch)
    for _ in range(2):
        assert proof.validate_dual_reference(other) is other
    assert domains == ['wire', 'physical', 'wire', 'physical']


def test_failed_geometry_does_not_populate_a_success_entry():
    inputs = fixture()
    inputs['physical_audit']['following_support']['minimum_support_clearance_lower_bound_m'] = .002999
    for _ in range(2):
        with pytest.raises(ValueError):
            proof.bind_dual_reference(**inputs)
    with proof._VALIDATED_CONTRACTS_LOCK:
        assert not proof._VALIDATED_CONTRACTS


def test_evicted_success_requires_complete_revalidation(monkeypatch):
    oldest = proof.bind_dual_reference(**fixture())
    for index in range(proof._VALIDATED_CONTRACT_LIMIT):
        inputs = fixture()
        inputs['following_model'] = replace(inputs['following_model'], binding_id='bounded-cache-%d' % index)
        proof.bind_dual_reference(**inputs)
    original_dispatch = proof._dispatch_geometry; domains = []
    def dispatch(*args):
        domains.append(args[1]); return original_dispatch(*args)
    monkeypatch.setattr(proof, '_dispatch_geometry', dispatch)
    assert proof.validate_dual_reference(oldest) is oldest
    assert domains == ['wire', 'physical']
    with proof._VALIDATED_CONTRACTS_LOCK:
        assert len(proof._VALIDATED_CONTRACTS) <= proof._VALIDATED_CONTRACT_LIMIT


def test_concurrent_reuse_does_not_cross_bind_proofs_or_returned_goals():
    contracts = []
    for index in range(12):
        inputs = fixture()
        inputs['following_model'] = replace(inputs['following_model'], binding_id='parallel-proof-%d' % index)
        contracts.append(proof.bind_dual_reference(**inputs))
    def check(index):
        contract = contracts[index % len(contracts)]
        assert proof.validate_dual_reference(contract) is contract
        with pytest.raises(ValueError):
            proof.validate_dual_reference(replace(contract, plan_sha256='0'*64))
        goal = contract.action_goal(); before = proof.message_bytes(goal)
        shift_last_point(goal.trajectory, .1)
        assert proof.message_bytes(contract.action_goal()) == before
        return contract.following_model.binding_id
    with ThreadPoolExecutor(max_workers=2) as workers:
        observed = list(workers.map(check, range(24)))
    assert observed == [contracts[i % 12].following_model.binding_id for i in range(24)]
