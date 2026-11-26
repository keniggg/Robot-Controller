"""Explicit Mock provider/source-copy tests; no physics or grasp acceptance."""
from copy import deepcopy
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from . import contact_geometry_baseline_candidate as candidate
from .evidence import canonical, reference


WORKSPACE = Path(__file__).resolve().parents[1]


class MockTrajectory:
    def __init__(self, names, start):
        self.joint_trajectory = NS(joint_names=list(names), points=[
            NS(positions=list(start), velocities=[0.]*6,
               accelerations=[2.4598346375151123e-5, 0., 0., 0., 0., 0.], effort=[], time_from_start=0.),
            NS(positions=[q+.001 for q in start], velocities=[0.]*6,
               accelerations=[-.0001]*6, effort=[], time_from_start=1.)])
        self.multi_dof_joint_trajectory = NS(points=[])

    def serialize(self, stream):
        stream.write(canonical(dict(names=self.joint_trajectory.joint_names,
            points=[vars(p) for p in self.joint_trajectory.points], multi_dof=[])))


@pytest.fixture
def api(monkeypatch):
    tests = WORKSPACE/'src/alicia_flexible_grasp_supervisor/tests'
    monkeypatch.syspath_prepend(str(tests))
    from test_motion_gateway_controller_start import MotionGateway
    from alicia_flexible_grasp.robot import following_model, contact_linear_compensation
    from alicia_flexible_grasp.robot.physical_reference_contract import physical_reference_from_wire
    return NS(gateway=MotionGateway, following=following_model, linear=contact_linear_compensation,
        physical_reference_from_wire=physical_reference_from_wire)


@pytest.fixture
def case(api):
    def make(bias=(.006, -.012, .003, 0., -.004, .002), domain='physical', counts=None):
        names = api.following.ARM_NAMES; quantum = api.following.SDK_QUANTUM_RAD
        counts = counts or (2048, 1800, 2300, 2100, 1800, 1024)
        sdk = [(q-2048)*quantum for q in counts]
        accepted = [q-b for q,b in zip(sdk, bias)]
        sample = dict(model_sha256='a'*64, epoch_ns=10_000_000_000, joint_names=list(names),
            sdk_stamp_ns=20_000_000_000, accepted_stamp_ns=20_002_000_000,
            sdk_positions_rad=sdk, accepted_positions_rad=accepted)
        model = api.following.source_bias_model(sample, binding_id='mock-current-episode',
            source_bias_limit_rad=[.09]*6)
        context = dict(epoch=model.epoch_ns, physical_reference_episode=NS(model=model))
        calls = []
        class MockNode:
            # The production domain adapter is used, with an explicitly Mock
            # completed-hold provider beneath it. This is not live provenance.
            _observation_reference_for_domain = api.gateway._observation_reference_for_domain
            _control_reference_epoch_ns = model.epoch_ns
            _physical_reference_lease = None
            def _observation_controller_hold(self, requested):
                calls.append(tuple(requested))
                if self.failure is not None: raise self.failure
                if self.on_read is not None: self.on_read()
                return self.hold
        node = MockNode(); node.failure = None; node.on_read = None
        node.hold = NS(positions=list(sdk), velocities=[0.]*6, accelerations=[0.]*6,
            controller_stamp_sec=20.1, sdk_stamp_sec=20.)
        start = accepted if domain == 'physical' else sdk
        trajectory = MockTrajectory(names, start)
        return NS(node=node, context=context, sample=sample, model=model, names=names,
            trajectory=trajectory, calls=calls, domain=domain)
    return make


@pytest.mark.parametrize('domain', ['physical', 'wire'])
@pytest.mark.parametrize('bias,counts', [
    ((0.,)*6, (2048, 1800, 2300, 2100, 1800, 1024)),
    ((.006, -.012, .003, 0., -.004, .002), (2100, 1900, 2400, 1950, 1600, 1100)),
    ((-.025, .018, -.009, .007, .004, -.003), (1800, 1850, 2500, 2200, 1750, 1200)),
])
def test_real_domain_adapter_preserves_provider_values_and_all_trajectory_bytes(case, domain, bias, counts):
    c = case(bias=bias, domain=domain, counts=counts); audit = []
    wire_before = candidate._api().wire_digest(c.trajectory)
    held_before = deepcopy(vars(c.node.hold)); sample_before = deepcopy(c.sample)
    result = candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain, audit=audit.append)
    expected = c.node.hold if domain == 'wire' else c.node._observation_reference_for_domain(c.names, c.model, domain)
    assert tuple(result.positions) == tuple(expected.positions)
    assert result.velocities == expected.velocities and result.accelerations == expected.accelerations
    if domain == 'wire': assert result is c.node.hold
    assert c.calls and all(names == c.names for names in c.calls)
    assert c.node.hold.__dict__ == held_before and c.sample == sample_before
    assert candidate._api().wire_digest(c.trajectory) == wire_before
    assert c.trajectory.joint_trajectory.points[0].accelerations[0] != 0.
    assert audit[0]['accepted'] and audit[0]['hold_values_modified'] is False
    assert audit[0]['trajectory_modified'] is False and audit[0]['execution_authorized'] is False


@pytest.mark.parametrize('field', ['velocities', 'accelerations'])
@pytest.mark.parametrize('domain', ['physical', 'wire'])
def test_live_nonzero_derivatives_are_rejected_without_zeroing_them(case, field, domain):
    c = case(domain=domain); getattr(c.node.hold, field)[3] = 1e-12; before = deepcopy(vars(c.node.hold)); audit = []
    with pytest.raises(ValueError, match='(?i)stationary'):
        candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain, audit=audit.append)
    assert vars(c.node.hold) == before and audit[0]['accepted'] is False


@pytest.mark.parametrize('reason', ['controller desired state is stale or future',
    'stationary reference lacks completed gateway command provenance',
    'manual control owns the arm', 'successful SDK/reference stamps are not paired',
    'driver reference is not admitted for automatic control', 'fresh actuation epoch unavailable'])
def test_original_provider_rejection_is_never_retried_or_replaced(case, reason):
    c = case(); error = candidate._api().error(reason); c.node.failure = error; audit = []
    with pytest.raises(type(error)) as caught:
        candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, c.domain, audit=audit.append)
    assert caught.value is error and len(c.calls) == 1
    assert audit[0]['accepted'] is False and audit[0]['reason'] == reason


@pytest.mark.parametrize('domain', ['physical', 'wire'])
@pytest.mark.parametrize('change', ['path_start', 'source_start', 'reference_start', 'missing_field', 'nonfinite'])
def test_changed_start_or_invalid_hold_cannot_be_hidden(case, domain, change):
    c = case(domain=domain)
    if change == 'path_start': c.trajectory.joint_trajectory.points[0].positions[0] += 2e-9
    elif change == 'source_start':
        key = 'accepted_positions_rad' if domain == 'physical' else 'sdk_positions_rad'
        c.sample[key][0] += 2e-9
    elif change == 'reference_start': c.node.hold.positions[0] += 2e-9
    elif change == 'missing_field': c.node.hold.accelerations = []
    else: c.node.hold.positions[0] = float('nan')
    with pytest.raises(ValueError):
        candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('domain', ['physical', 'wire'])
def test_original_one_nanoradian_start_tolerance_is_unchanged(case, domain):
    c = case(domain=domain); c.trajectory.joint_trajectory.points[0].positions[0] += .5e-9
    candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('change', ['missing_model', 'wrong_model', 'wrong_epoch', 'node_epoch',
    'active_model', 'bias_cap', 'source_bounds', 'wrong_names', 'invalid_domain', 'missing_provider'])
def test_model_epoch_domain_and_original_bounds_remain_mandatory(case, change):
    c = case(); domain = c.domain
    if change == 'missing_model': c.context['physical_reference_episode'] = None
    elif change == 'wrong_model': c.context['physical_reference_episode'].model = NS()
    elif change == 'wrong_epoch': c.context['epoch'] += 1
    elif change == 'node_epoch': c.node._control_reference_epoch_ns += 1
    elif change == 'active_model': c.node._physical_reference_lease = NS(model=replace(c.model, binding_id='other'))
    elif change == 'bias_cap': c.context['physical_reference_episode'].model = replace(c.model, source_bias_limit_rad=(.1,)*6)
    elif change == 'source_bounds': c.context['physical_reference_episode'].model = replace(c.model, source_accepted_positions_rad=(4.,)*6)
    elif change == 'wrong_names': c.trajectory.joint_trajectory.joint_names[0] = 'other'
    elif change == 'invalid_domain': domain = 'camera'
    else: c.node._observation_reference_for_domain = None
    with pytest.raises(ValueError):
        candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, domain)


@pytest.mark.parametrize('change', ['path', 'sample', 'episode', 'model'])
def test_provider_cannot_change_frozen_path_source_or_current_episode(case, change):
    c = case()
    def mutate():
        if change == 'path': c.trajectory.joint_trajectory.points[1].positions[0] += .001
        elif change == 'sample': c.sample['unrelated_new_field'] = 'changed during provider read'
        elif change == 'episode': c.context['physical_reference_episode'] = NS(model=c.model)
        else: c.context['physical_reference_episode'].model = replace(c.model, binding_id='changed')
    c.node.on_read = mutate
    with pytest.raises(ValueError, match='SOURCE_CHANGED'):
        candidate.geometry_baseline(c.node, c.context, c.trajectory, c.sample, c.domain)


@pytest.mark.parametrize('enabled,phase,execution,clock', [
    (1, True, True, 'physics'), (True, False, True, 'physics'),
    (True, True, False, 'physics'), (True, True, True, 'wall'), (True, 1, True, 'physics')])
def test_candidate_is_only_explicit_qualified_virtual_physics_scope(enabled, phase, execution, clock):
    with pytest.raises(ValueError):
        candidate.validate_scope(enabled, qualified_phase=phase, virtual_execution=execution, task_clock=clock)


def test_disabled_install_does_not_import_source_or_touch_output(monkeypatch, tmp_path):
    monkeypatch.setattr(candidate, 'bound_output', lambda: pytest.fail('disabled output access'))
    monkeypatch.setattr(candidate, '_api', lambda: pytest.fail('disabled production imports'))
    candidate.install(NS(), tmp_path/'absent')()
    assert not (tmp_path/'absent').exists()


def test_exact_two_argument_copy_preserves_all_other_handler_ast(api):
    original = api.linear.ContactLinearCompensationGateway._handle_contact_linear
    before, after, proof = candidate.transformed_source(original)
    assert proof['transforms'] == 2 and proof['all_other_ast_unchanged']
    assert proof['trajectory_construction_unchanged'] and proof['original_validators_unchanged']
    assert hashlib.sha256(before.encode()).hexdigest() == candidate.EXPECTED_HANDLER_SHA256
    assert after.count('_isolated_contact_geometry_baseline(') == 2
    assert "sample, 'physical'))" in after and "sample, 'wire'))" in after


def test_unexpected_source_change_fails_closed_even_outside_two_arguments(api, monkeypatch):
    original = api.linear.ContactLinearCompensationGateway._handle_contact_linear
    before = candidate.textwrap.dedent(candidate.inspect.getsource(original))
    monkeypatch.setattr(candidate.inspect, 'getsource', lambda _: before.replace("validation_stage='request_context'", "validation_stage='changed'"))
    with pytest.raises(ValueError, match='reviewed source'):
        candidate.transformed_source(original)


def test_install_and_restore_are_per_instance_and_leave_production_bytes_unchanged(api, monkeypatch, tmp_path):
    cls = api.linear.ContactLinearCompensationGateway
    original = cls._handle_contact_linear; source = Path(candidate.inspect.getsourcefile(original)); before = reference(source)
    node = cls.__new__(cls); other = cls.__new__(cls)
    monkeypatch.setattr(candidate, 'bound_output', lambda: tmp_path)
    output = tmp_path/'candidate'
    restore = candidate.install(node, output, enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics')
    assert cls._handle_contact_linear is original and other._handle_contact_linear.__func__ is original
    assert node._handle_contact_linear.__self__ is node
    assert node._handle_contact_linear.__isolated_contact_geometry_baseline_candidate__ is True
    assert reference(source) == before
    report = json.loads((output/'configuration.json').read_bytes())
    assert report['proof']['baseline_arguments_only'] and report['zero_derivatives_synthesized'] is False
    with pytest.raises(ValueError, match='already installed'):
        candidate.install(node, tmp_path/'twice', enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics')
    restore()
    assert '_handle_contact_linear' not in vars(node) and node._handle_contact_linear.__func__ is original
    assert reference(source) == before


def test_enabled_install_rejects_output_outside_bound_experiment(api, monkeypatch, tmp_path):
    node = api.linear.ContactLinearCompensationGateway.__new__(api.linear.ContactLinearCompensationGateway)
    monkeypatch.setattr(candidate, 'bound_output', lambda: tmp_path/'owned')
    with pytest.raises(ValueError, match='verified isolated experiment'):
        candidate.install(node, tmp_path/'outside', enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics')
