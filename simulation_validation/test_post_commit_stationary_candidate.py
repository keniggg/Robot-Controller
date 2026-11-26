"""Original typed lease with explicit Mock peers/clocks; no physics acceptance."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from . import post_commit_stationary_candidate as candidate
from .evidence import reference


WORKSPACE = Path(__file__).resolve().parents[1]


@pytest.fixture
def api(monkeypatch):
    monkeypatch.syspath_prepend(str(WORKSPACE/'src/alicia_flexible_grasp_supervisor/tests'))
    from test_motion_gateway_controller_start import MotionGateway
    from test_r22_typed_client_independent import case
    from alicia_flexible_grasp.robot import physical_reference_contract as contracts
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    import rospy
    return NS(gateway=MotionGateway, case=case, contracts=contracts, wire_digest=wire_digest, rospy=rospy)


@pytest.fixture
def case(api, monkeypatch):
    """Actual typed query validation beneath injected peer evidence and time."""
    c = api.case(); old = c.contract
    wire, physical = old.wire_plan(), old.physical_plan()
    for plan in (wire, physical):
        plan.joint_trajectory.header.stamp = api.rospy.Time.from_sec(10.8)
    wa, pa = json.loads(old.wire_audit_json), json.loads(old.physical_audit_json)
    wa['trajectory_sha256'] = api.wire_digest(wire)
    pa['trajectory_sha256'] = api.wire_digest(physical)
    def ref(v): return NS(positions=v[0], velocities=v[1], accelerations=v[2])
    wa['wire_reference_contract'] = api.contracts.commanded_reference_bounds(wire, ref(old.wire_reference), .5)
    contract = api.contracts.bind_dual_reference(wire, physical, wa, pa,
        following_model=old.following_model, wire_reference=ref(old.wire_reference),
        physical_reference=ref(old.physical_reference))
    c.contract = c.lease.contract = contract
    for field in ('proof_sha256', 'physical_trajectory_sha256', 'wire_trajectory_sha256'):
        setattr(c.lease.template, field, getattr(contract, field))
    c.lease.prepare(); c.lease.commit(); c.events.clear()
    params = dict(strict_execution_controller_sync_timeout_sec=2., strict_execution_controller_sync_duration_sec=.3)
    original_api = candidate._api()
    # The original independent lease fixture intentionally uses an NS request
    # factory; canonicalize only this Mock descriptor. Real ROS objects retain
    # the original production byte serializer in the actual candidate.
    def bytes_of(value):
        if isinstance(value, NS): return json.dumps(vars(value), sort_keys=True, default=repr).encode()
        return original_api.message_bytes(value)
    monkeypatch.setattr(candidate, '_api', lambda: NS(lease_type=type(c.lease),
        message_bytes=bytes_of, error=original_api.error,
        rospy=NS(get_param=lambda name, default:params, is_shutdown=lambda:False)))
    c.manual = False; c.fault = None; c.on_sleep = None; c.on_provider = None
    c.provider_calls = 0; c.sleeps = 0; c.audit = []; c.params = params
    c.node = NS(joint_names=['Joint%d' % i for i in range(1, 7)]+['right_finger'],
        _physical_reference_lease=c.lease, _control_reference_epoch_ns=c.lease.model.epoch_ns,
        _manual_control_active=lambda:c.manual)
    def provider(names):
        c.provider_calls += 1
        if c.on_provider is not None: c.on_provider()
        return NS(positions=contract.wire_reference[0], velocities=[0.]*6, accelerations=[0.]*6)
    c.node._controller_reference_for_execution = provider
    c.mode = 'restabilize'
    def transport(peer):
        def call(request):
            response = peer(request); s = response.state; now = c.clock.ros
            elapsed = now-10_000_000_000
            # Frozen Mock timeline: pre-COMMIT cache, then an actually supplied
            # later SDK sample with lost continuity, then four 100ms samples.
            post = elapsed >= 10_000_000
            s.sdk_stamp_ns = (10_010_000_000 + ((elapsed-10_000_000)//100_000_000)*100_000_000
                if post else 9_990_000_000)
            s.encoder_stamp_ns = s.controller_stamp_ns = now
            s.stationary = elapsed < 10_000_000 or elapsed >= 310_000_000
            if c.mode == 'old_stable': s.sdk_stamp_ns = 9_990_000_000; s.stationary = True
            if c.mode == 'pending': s.pending_complete = False
            if c.mode == 'unstable': s.stationary = False
            if c.fault is not None: c.fault(peer, response)
            return response
        return call
    c.lease.driver_call = transport(c.driver); c.lease.hardware_call = transport(c.hardware)
    def sleep(_duration):
        c.sleeps += 1
        c.clock.ros += 10_000_000; c.clock.mono = 100.+(c.clock.ros-10_000_000_000)/1e9
        if c.on_sleep is not None: c.on_sleep()
    monkeypatch.setattr(candidate.time, 'sleep', sleep)
    return c


def run(c):
    return candidate.wait_post_commit_stationary(c.node, c.lease, audit=c.audit.append)


def test_mock_original_typed_receipts_recover_only_after_post_commit_stationary_history(case):
    c = case; old_template = deepcopy(vars(c.lease.template)); old_contract = c.lease.contract
    old_deadlines = (c.lease.local_deadline, c.lease.outer_deadline)
    states = run(c)
    assert c.clock.ros == 10_310_000_000 and c.sleeps == 31
    assert all(s.stationary and s.pending_complete for s in states)
    assert c.audit[0]['accepted'] and c.audit[0]['polls'] == 32
    assert [r['receipts'][0]['stationary'] for r in c.audit[0]['transitions']] == [True, False, True]
    assert c.audit[0]['transitions'][0]['receipts'][0]['post_commit_sdk'] is False
    assert vars(c.lease.template) == old_template and c.lease.contract is old_contract
    assert (c.lease.local_deadline, c.lease.outer_deadline) == old_deadlines
    assert all(op == c.lease.QUERY for _, op, _ in c.events)
    assert c.lease.armed_envelope is None and c.audit[0]['action_submitted'] is False
    assert 'owner_token' not in json.dumps(c.audit) and 'goal_token' not in json.dumps(c.audit)


@pytest.mark.parametrize('mode', ['old_stable', 'pending', 'unstable'])
def test_old_stable_cache_or_incomplete_evidence_cannot_pass_fixed_start(case, mode):
    c = case; c.mode = mode
    with pytest.raises(ValueError, match='POST_COMMIT_STATIONARY_(TIMEOUT|SOURCE_STALE)'):
        run(c)
    assert c.clock.ros <= 10_800_000_000 and c.audit[0]['accepted'] is False
    assert not any(op == c.lease.ARM for _,op,_ in c.events)


@pytest.mark.parametrize('field,value', [('owner_token', 'wrong'), ('epoch_ns', 1),
    ('binding_id', 'wrong'), ('selection_generation', 100), ('phase', 6),
    ('output_gated', True), ('evidence_valid', False), ('sdk_counts', [1]*6),
    ('sdk_stamp_ns', 0), ('sdk_stamp_ns', 11_000_000_000),
    ('encoder_stamp_ns', 9_000_000_000), ('controller_stamp_ns', 0)])
def test_original_typed_binding_and_additional_source_checks_reject_without_retry(case, field, value):
    c = case
    c.fault = lambda peer, response:setattr(response.state, field, value) if peer is c.hardware else None
    with pytest.raises(ValueError): run(c)
    assert c.sleeps == 0 and c.audit[0]['accepted'] is False


@pytest.mark.parametrize('change', ['manual', 'epoch', 'lease', 'template', 'local_deadline', 'outer_deadline', 'armed'])
def test_live_ownership_or_frozen_binding_change_rejects(case, change):
    c = case
    def mutate():
        if change == 'manual': c.manual = True
        elif change == 'epoch': c.node._control_reference_epoch_ns += 1
        elif change == 'lease': c.node._physical_reference_lease = None
        elif change == 'template': c.lease.template.owner_token = 'changed'
        elif change == 'local_deadline': c.lease.local_deadline += 1
        elif change == 'outer_deadline': c.lease.outer_deadline += 1
        else: c.lease.armed_envelope = NS()
    c.on_sleep = mutate
    with pytest.raises(ValueError): run(c)
    assert c.sleeps == 1 and c.audit[0]['accepted'] is False


@pytest.mark.parametrize('boundary', ['lease', 'configured', 'fixed_start'])
def test_each_original_budget_caps_wait_without_renewal(case, boundary):
    c = case; c.mode = 'unstable'
    if boundary == 'lease': c.lease.local_deadline = 100.15
    if boundary == 'configured':
        c.params.update(strict_execution_controller_sync_timeout_sec=.15, strict_execution_controller_sync_duration_sec=.05)
    expected = 10_800_000_000 if boundary == 'fixed_start' else 10_150_000_000
    with pytest.raises(ValueError): run(c)
    assert c.clock.ros == expected and c.audit[0]['accepted'] is False


def test_original_controller_rejection_propagates_once_with_sanitized_audit(case):
    c = case; error = ValueError('original controller rejection owner_token=secret')
    def reject(): raise error
    c.on_provider = reject
    with pytest.raises(ValueError) as caught: run(c)
    assert caught.value is error and c.provider_calls == 1 and c.sleeps == 0
    assert c.audit[0]['reason_code'] == 'ORIGINAL_VALIDATOR_REJECTED'
    assert 'secret' not in json.dumps(c.audit)


def test_original_controller_internal_wait_cannot_overrun_helper_start_bound(case):
    c = case
    def overrun(): c.clock.ros = 10_800_000_000; c.clock.mono = 100.8
    c.on_provider = overrun
    with pytest.raises(ValueError, match='POST_COMMIT_STATIONARY_TIMEOUT'): run(c)
    assert not c.events and c.audit[0]['accepted'] is False


def test_later_arm_failure_is_preserved_without_candidate_retry(case):
    c = case; run(c); before = len(c.events)
    c.hardware.fail_op = c.lease.ARM
    # Use an original valid, newly timestamped exact envelope after the wait.
    c.envelope.goal = c.contract.action_goal()
    from rospy import Time
    c.envelope.goal_id.stamp = Time(c.clock.ros//10**9, c.clock.ros%10**9)
    with pytest.raises(ValueError, match='INJECTED_REJECT'): c.lease.arm(c.envelope)
    assert [(name, op) for name,op,_ in c.events[before:]] == [('hardware', c.lease.ARM)]


@pytest.mark.parametrize('enabled,phase,execution,clock', [(1,True,True,'physics'),
    (True,False,True,'physics'), (True,True,False,'physics'), (True,True,True,'wall'),
    (True,1,True,'physics')])
def test_candidate_scope_fails_closed(enabled, phase, execution, clock):
    with pytest.raises(ValueError):
        candidate.validate_scope(enabled, qualified_phase=phase, virtual_execution=execution, task_clock=clock)


def test_disabled_candidate_does_not_access_source_or_output(monkeypatch, tmp_path):
    monkeypatch.setattr(candidate, 'bound_output', lambda:pytest.fail('disabled storage access'))
    candidate.install(NS(), tmp_path/'absent')()
    assert not (tmp_path/'absent').exists()


def test_exact_original_source_one_call_insertion_and_instance_restore(api, monkeypatch, tmp_path):
    cls = api.gateway; original = cls._prepare_physical_reference_lease
    before, after, proof = candidate.transformed_source(original)
    assert hashlib.sha256(before.encode()).hexdigest() == candidate.EXPECTED_HANDLER_SHA256
    assert after.replace(candidate.ADDITION, '') == before
    assert proof['all_other_ast_unchanged'] and proof['original_final_controller_check_retained']
    source = Path(candidate.inspect.getsourcefile(original)); original_file = reference(source)
    node, other = cls.__new__(cls), cls.__new__(cls)
    monkeypatch.setattr(candidate, 'bound_output', lambda:tmp_path)
    restore = candidate.install(node, tmp_path/'candidate', enabled=True,
        qualified_phase=True, virtual_execution=True, task_clock='physics')
    assert cls._prepare_physical_reference_lease is original
    assert other._prepare_physical_reference_lease.__func__ is original
    assert node._prepare_physical_reference_lease.__isolated_post_commit_stationary_candidate__
    assert reference(source) == original_file
    with pytest.raises(ValueError, match='already installed'):
        candidate.install(node, tmp_path/'twice', enabled=True,
            qualified_phase=True, virtual_execution=True, task_clock='physics')
    restore()
    assert '_prepare_physical_reference_lease' not in vars(node)
    assert node._prepare_physical_reference_lease.__func__ is original
    assert reference(source) == original_file


def test_unreviewed_source_edit_rejects_before_install(api, monkeypatch):
    original = api.gateway._prepare_physical_reference_lease
    before = candidate.textwrap.dedent(candidate.inspect.getsource(original))
    monkeypatch.setattr(candidate.inspect, 'getsource', lambda _:before.replace('return True', 'return False'))
    with pytest.raises(ValueError, match='reviewed source'): candidate.transformed_source(original)


def test_output_must_bind_verified_experiment(api, monkeypatch, tmp_path):
    node = api.gateway.__new__(api.gateway)
    monkeypatch.setattr(candidate, 'bound_output', lambda:tmp_path/'owned')
    with pytest.raises(ValueError, match='verified isolated experiment'):
        candidate.install(node, tmp_path/'outside', enabled=True,
            qualified_phase=True, virtual_execution=True, task_clock='physics')
