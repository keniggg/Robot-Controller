"""Candidate-only source-bound checks; injected transports, no ROS/device I/O.

The isolated candidate's existing fixtures supply independent source pairs and
the actual MotionGateway domain adapter. Stronger cases below also run the real
gateway completed-reference chain against its existing typed-lease fixtures.
These checks grant no hardware, grasp, timing, or deployment acceptance.
"""
import ast
from copy import deepcopy
from dataclasses import replace
import inspect
import json
import textwrap
from types import SimpleNamespace as NS

import pytest

from simulation_validation.test_contact_geometry_baseline_candidate import (
    api, case, MockTrajectory,
)
from alicia_flexible_grasp.robot import contact_geometry_baseline as baseline
from alicia_flexible_grasp.robot.observation_path_guard import wire_digest


DOMAINS = ('physical', 'wire')
BIASES_AND_COUNTS = (
    ((0.,)*6, (2048, 1800, 2300, 2100, 1800, 1024)),
    ((.006, -.012, .003, 0., -.004, .002), (2100, 1900, 2400, 1950, 1600, 1100)),
    ((-.025, .018, -.009, .007, .004, -.003), (1800, 1850, 2500, 2200, 1750, 1200)),
)


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('bias,counts', BIASES_AND_COUNTS)
def test_actual_domain_adapter_keeps_nonzero_path_derivatives_and_source_bytes(
        case, domain, bias, counts):
    c = case(domain=domain, bias=bias, counts=counts)
    original = (wire_digest(c.trajectory), deepcopy(c.sample), deepcopy(vars(c.node.hold)))
    result = baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)
    expected_key = 'accepted_positions_rad' if domain == 'physical' else 'sdk_positions_rad'
    assert tuple(result.positions) == tuple(c.sample[expected_key])
    assert all(v == 0. for v in result.velocities + result.accelerations)
    if domain == 'wire':
        assert result is c.node.hold
    assert c.calls == [c.names]
    assert c.trajectory.joint_trajectory.points[0].accelerations[0] != 0.
    assert (wire_digest(c.trajectory), c.sample, vars(c.node.hold)) == original
    assert c.context['physical_reference_episode'].model is c.model


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('field', ('velocities', 'accelerations'))
def test_live_nonzero_derivative_is_rejected_without_zeroing(case, domain, field):
    c = case(domain=domain)
    getattr(c.node.hold, field)[3] = 1e-12
    before = deepcopy(vars(c.node.hold))
    with pytest.raises(ValueError, match='(?i)stationary'):
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)
    assert vars(c.node.hold) == before
    assert c.calls == [c.names]


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('reason', (
    'controller desired state is stale or future',
    'stationary reference lacks completed gateway command provenance',
    'manual control owns the arm',
    'successful SDK/reference stamps are not paired',
    'driver reference is not admitted for automatic control',
    'fresh actuation epoch unavailable',
))
def test_original_provider_exception_is_propagated_once_without_fallback(case, domain, reason):
    c = case(domain=domain)
    error = ValueError(reason)
    c.node.failure = error
    before = (wire_digest(c.trajectory), deepcopy(c.sample), deepcopy(vars(c.node.hold)))
    with pytest.raises(ValueError) as caught:
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)
    assert caught.value is error
    assert c.calls == [c.names]
    assert (wire_digest(c.trajectory), c.sample, vars(c.node.hold)) == before


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('change', (
    'path_start', 'source_start', 'reference_start', 'missing_field', 'nonfinite',
))
def test_changed_start_or_invalid_live_hold_is_not_replaced(case, domain, change):
    c = case(domain=domain)
    if change == 'path_start':
        c.trajectory.joint_trajectory.points[0].positions[0] += 2e-9
    elif change == 'source_start':
        c.sample['accepted_positions_rad' if domain == 'physical' else 'sdk_positions_rad'][0] += 2e-9
    elif change == 'reference_start':
        c.node.hold.positions[0] += 2e-9
    elif change == 'missing_field':
        c.node.hold.accelerations = []
    else:
        c.node.hold.positions[0] = float('nan')
    with pytest.raises(ValueError):
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('domain', DOMAINS)
def test_original_one_nanoradian_start_contract_is_not_tightened_or_relaxed(case, domain):
    c = case(domain=domain)
    c.trajectory.joint_trajectory.points[0].positions[0] += .5e-9
    baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)
    c.trajectory.joint_trajectory.points[0].positions[0] += 2e-9
    with pytest.raises(ValueError):
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('change', (
    'missing_model', 'wrong_model', 'context_epoch', 'node_epoch', 'active_model',
    'bias_cap', 'source_bounds', 'wrong_names', 'invalid_domain', 'missing_provider',
))
def test_source_binding_epoch_and_active_model_cannot_be_skipped_in_either_domain(case, domain, change):
    c = case(domain=domain)
    if change == 'missing_model':
        c.context['physical_reference_episode'] = None
    elif change == 'wrong_model':
        c.context['physical_reference_episode'].model = NS()
    elif change == 'context_epoch':
        c.context['epoch'] += 1
    elif change == 'node_epoch':
        c.node._control_reference_epoch_ns += 1
    elif change == 'active_model':
        c.node._physical_reference_lease = NS(model=replace(c.model, binding_id='other-owner-model'))
    elif change == 'bias_cap':
        c.context['physical_reference_episode'].model = replace(c.model, source_bias_limit_rad=(.1,)*6)
    elif change == 'source_bounds':
        c.context['physical_reference_episode'].model = replace(c.model, source_accepted_positions_rad=(4.,)*6)
    elif change == 'wrong_names':
        c.trajectory.joint_trajectory.joint_names[0] = 'other'
    elif change == 'invalid_domain':
        domain = 'camera'
    else:
        c.node._observation_reference_for_domain = None
    with pytest.raises(ValueError):
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('change', (
    'path', 'sample', 'episode', 'model', 'lease_identity', 'lease_model',
    'context_epoch', 'node_epoch',
))
def test_provider_read_cannot_mutate_the_frozen_inputs_or_change_current_owner(case, domain, change):
    c = case(domain=domain)
    lease = NS(model=c.model)
    c.node._physical_reference_lease = lease

    def mutate():
        if change == 'path':
            c.trajectory.joint_trajectory.points[1].positions[0] += .001
        elif change == 'sample':
            c.sample['provider_mutated_source'] = True
        elif change == 'episode':
            c.context['physical_reference_episode'] = NS(model=c.model)
        elif change == 'model':
            c.context['physical_reference_episode'].model = replace(c.model, binding_id='changed-episode-model')
        elif change == 'lease_identity':
            c.node._physical_reference_lease = NS(model=c.model)
        elif change == 'lease_model':
            lease.model = replace(c.model, binding_id='changed-lease-model')
        elif change == 'context_epoch':
            c.context['epoch'] += 1
        else:
            c.node._control_reference_epoch_ns += 1

    c.node.on_read = mutate
    with pytest.raises(ValueError):
        baseline.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)
    assert c.calls == [c.names]


def _completed_gateway_case(api, monkeypatch, domain):
    # Existing independent fixture uses real PhysicalReferenceLease and gateway
    # methods, while its driver/hardware transports are explicitly injected.
    from test_r22_typed_client_independent import case as typed_case, prepared
    from test_r22_gateway_reference_independent import gateway, terminal
    c = terminal(prepared(typed_case()))
    node = gateway(c, monkeypatch)
    node._driver_reference_sub = object()
    node._record_completed_controller_reference(c.contract.wire_plan())
    model = c.lease.model
    wire = tuple(c.contract.wire_plan().joint_trajectory.points[-1].positions)
    physical = tuple(c.contract.physical_plan().joint_trajectory.points[-1].positions)
    sample = dict(model_sha256=model.model_sha256, epoch_ns=model.epoch_ns,
        joint_names=list(model.joint_names), sdk_stamp_ns=c.clock.ros,
        accepted_stamp_ns=c.clock.ros, sdk_positions_rad=list(wire),
        accepted_positions_rad=list(physical))
    context = dict(epoch=model.epoch_ns, physical_reference_episode=NS(model=model))
    trajectory = MockTrajectory(model.joint_names, physical if domain == 'physical' else wire)
    return c, node, context, trajectory, sample


@pytest.mark.parametrize('domain', DOMAINS)
def test_real_completed_gateway_and_typed_lease_provide_the_baseline(api, monkeypatch, domain):
    c, node, context, trajectory, sample = _completed_gateway_case(api, monkeypatch, domain)
    before = (wire_digest(trajectory), deepcopy(sample), c.lease.model.digest,
        c.lease.local_deadline, c.lease.outer_deadline)
    result = baseline.geometry_baseline(node, context, trajectory, sample, domain)
    expected = sample['accepted_positions_rad' if domain == 'physical' else 'sdk_positions_rad']
    assert tuple(result.positions) == tuple(expected)
    assert all(value == 0. for value in result.velocities + result.accelerations)
    assert c.driver.phase == c.hardware.phase == c.lease.ACTIVE_IDLE
    assert node._completed_command_reference['physical_reference']['release_verified'] is False
    assert (wire_digest(trajectory), sample, c.lease.model.digest,
        c.lease.local_deadline, c.lease.outer_deadline) == before


@pytest.mark.parametrize('domain', DOMAINS)
@pytest.mark.parametrize('fault', ('manual', 'no_completion', 'sdk_words', 'moving_controller'))
def test_real_gateway_provider_rejection_cannot_create_a_synthetic_hold(api, monkeypatch, domain, fault):
    c, node, context, trajectory, sample = _completed_gateway_case(api, monkeypatch, domain)
    if fault == 'manual':
        node._manual_control_active = lambda: True
    elif fault == 'no_completion':
        node._completed_command_reference = None
    elif fault == 'sdk_words':
        snapshot = node._command_reference_snapshot()
        snapshot.positions = list(snapshot.positions)
        snapshot.positions[0] += 10*api.following.SDK_QUANTUM_RAD
        node._command_reference_snapshot = lambda: snapshot
    else:
        original = node._stationary_controller_reference

        def moving(names, **kwargs):
            reference = original(names, **kwargs)
            reference.velocities[0] = 1e-12
            return reference

        node._stationary_controller_reference = moving
    before = wire_digest(trajectory), deepcopy(sample)
    with pytest.raises(ValueError):
        baseline.geometry_baseline(node, context, trajectory, sample, domain)
    assert (wire_digest(trajectory), sample) == before


def test_actual_handler_limits_the_new_baseline_to_the_mapped_route(api):
    source = textwrap.dedent(inspect.getsource(api.linear.ContactLinearCompensationGateway._handle_contact_linear))
    tree = ast.parse(source)
    checked = []
    for node in ast.walk(tree):
        if (not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name)
                or node.func.id != 'validate_observation_trajectory'
                or not node.args or not isinstance(node.args[0], ast.Name)
                or node.args[0].id not in ('nominal', 'shifted')):
            continue
        name = node.args[0].id
        assert len(node.args) == 6 and not node.keywords
        argument = node.args[-1]
        assert isinstance(argument, ast.IfExp)
        assert any(isinstance(part, ast.Name) and part.id == 'mapped' for part in ast.walk(argument.test))
        old = ast.parse(name+'.joint_trajectory.points[0]', mode='eval').body
        assert ast.dump(argument.orelse) == ast.dump(old)
        calls = [part for part in ast.walk(argument.body) if isinstance(part, ast.Call)]
        assert any((isinstance(part.func, ast.Name) and part.func.id == 'geometry_baseline')
            or (isinstance(part.func, ast.Attribute) and part.func.attr == 'geometry_baseline') for part in calls)
        checked.append(name)
    assert sorted(checked) == ['nominal', 'shifted']


@pytest.mark.parametrize('index', (1, 2))
def test_original_unmapped_handler_still_runs_without_creating_a_model(api, monkeypatch, index):
    from test_contact_linear_compensation import gateway_case
    node, planner, plan, sample = gateway_case(monkeypatch, index)
    callback = node.handle_contact_approach if index == 1 else node.handle_contact_grasp_pose
    result = callback(NS(plan=plan, execute=False))
    assert result.success, result.message
    assert node._contact_linear_cache['context'].get('physical_reference_episode') is None
    assert 'following_reference' not in node._contact_linear_cache['evidence']
    planner._execute_cached_pose_plan.assert_not_called()
    node._ensure_trajectory_controllers_started.assert_not_called()
    # This is preserved legacy routing, not evidence that its point-0 baseline
    # problem has been corrected in the unmapped production branch.
