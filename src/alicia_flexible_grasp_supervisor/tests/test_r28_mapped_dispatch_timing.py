"""Offline dispatch timing through the original episode, lease and send hook.

The CAD numbers are the explicitly synthetic r22 proof fixture. Clocks, fresh
packets and transports are simulated; no ROS node/service/device is contacted.
The original dual-contract and action-binding validators actually execute;
full path audits and qualified-session inputs remain synthetic test fixtures.
A deterministic blocking cost is added after each successful _dispatch_geometry
call, including both physical checks that action_goal retains with a warm cache.
This is a controlled timing comparison, not a replay of the unavailable complete
R2 near-field contract or evidence of hardware arrival or grasp success.
"""
from collections import Counter, OrderedDict
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
import rospy
from actionlib_msgs.msg import GoalID
from control_msgs.msg import FollowJointTrajectoryActionGoal
from std_msgs.msg import Header

from alicia_flexible_grasp.robot import mapped_contact_execution as episode_module
from alicia_flexible_grasp.robot import physical_reference_client as client_module
from alicia_flexible_grasp.robot import physical_reference_contract as proof_module
from alicia_flexible_grasp.robot.contracted_trajectory import ContractedTrajectoryExecutor
from alicia_flexible_grasp.robot.mapped_contact_execution import MappedContactEpisode
from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
from alicia_flexible_grasp.robot.physical_reference_contract import (
    commanded_reference_bounds, message_bytes, physical_plan_from_wire,
)
from alicia_flexible_grasp.robot.stationary_following import stationary_following_error
from test_r22_dual_reference_independent import fixture as proof_fixture
from test_r22_typed_client_independent import R26Peer
from test_stationary_following import XML, fixture as stationary_fixture


class SimulatedClock:
    def __init__(self):
        self.ros = 10_050_000_000
        self.monotonic_ns = 100_000_000_000
        self.costs = []

    @property
    def mono(self):
        return self.monotonic_ns * 1e-9

    def now(self):
        return self.mono

    def stamp(self):
        return rospy.Time(self.ros // 10**9, self.ros % 10**9)

    def advance(self, seconds, *, label, ros=True, mono=True):
        ns = round(seconds * 1e9)
        if ros:
            self.ros += ns
        if mono:
            self.monotonic_ns += ns
        self.costs.append((label, ns, self.ros, self.monotonic_ns))


def build_case(monkeypatch, *, cached=True, fault=None, short_budget=None):
    """Keep all admission/dispatch classes real; substitute external inputs.

    Cold comparison disables only cache lookup/insertion. It therefore runs
    the original rebuild-and-compare branch at every validation boundary.
    It does not replace a validator with a fake success or synthesize a lease.
    """
    clock = SimulatedClock()
    c = NS(clock=clock, fault=fault, geometry=[], events=[], live=[],
           published=[], publish_times=[], cancelled=[], holds=[], waits=[],
           samples=[], result=None, error=None, send_calls=0)
    monkeypatch.setattr(proof_module, '_VALIDATED_CONTRACTS', OrderedDict())
    if not cached:
        monkeypatch.setattr(proof_module, '_already_validated_contract', lambda _: False)
        monkeypatch.setattr(proof_module, '_remember_validated_contract', lambda _: None)
    original_geometry = proof_module._dispatch_geometry

    def checked_geometry(kind, domain, audit, plan, reference, model):
        result = original_geometry(kind, domain, audit, plan, reference, model)
        c.geometry.append(domain)
        clock.advance(.25, label='complete_geometry_' + domain)
        return result

    monkeypatch.setattr(proof_module, '_dispatch_geometry', checked_geometry)
    fake_time = NS(monotonic=clock.now, perf_counter=clock.now,
                   sleep=lambda dt: clock.advance(dt, label='protocol_wait'))
    monkeypatch.setattr(episode_module, 'time', fake_time)
    monkeypatch.setattr(client_module, 'time', fake_time)
    monkeypatch.setattr(rospy.Time, 'now', staticmethod(clock.stamp))
    monkeypatch.setattr(rospy, 'get_time', lambda: clock.ros * 1e-9)
    monkeypatch.setattr(rospy, 'is_shutdown', lambda: False)
    monkeypatch.setattr(rospy, 'loginfo', lambda *a, **kw: None)
    identifiers = iter(('r28-synthetic-model', 'r28-synthetic-goal'))
    monkeypatch.setattr(episode_module, 'uuid', NS(uuid4=lambda: NS(hex=next(identifiers))))

    fixture = proof_fixture()
    constraints = deepcopy(fixture['wire_audit']['controller_constraints_snapshot'])
    params = {'/alicia_controller/constraints': constraints,
              '/alicia_controller/stop_trajectory_duration': .5}
    monkeypatch.setattr(rospy, 'get_param',
                        lambda key, default=None: deepcopy(params.get(key, default)))
    selection = dict(generation=1, mode='unknown', strategy='observe_return',
                     stamp_ns=9_000_000_000)
    scene = NS(digest='d' * 64, track_id='synthetic-r28-target')
    context = dict(config={episode_module.ENABLED_KEY: True},
                   plan=NS(model_choice='unknown_tabletop'), epoch=9_000_000_000,
                   revocation=0, selection=selection, scene=scene, model=XML,
                   deadline=119. if short_budget == 'monotonic' else 160.)
    session = dict(session_id='synthetic-r28-session',
                   deadline_ns=29_000_000_000 if short_budget == 'ros' else 110_000_000_000)
    origin = dict(selection=deepcopy(selection), epoch=context['epoch'], revocation=0,
                  model=XML, config=deepcopy(context['config']), scene=scene,
                  identity='synthetic-r28-owner', deadline=200., view_session=session)
    node = NS(_physical_reference_lease=None, _observe_return_origin=origin)
    node._validated_observe_return_view_session = lambda captured, value: value
    fk, sdk, accepted = stationary_fixture()
    sample = stationary_following_error(fk, sdk, accepted,
        now_sec=clock.ros * 1e-9, epoch_ns=context['epoch'])
    validations = []
    episode = MappedContactEpisode.capture(node, context, sample, 'nominal_pregrasp',
        lambda: validations.append((clock.ros, clock.mono)))
    c.episode, c.node, c.context = episode, node, context
    c.original_deadlines = (episode.outer_deadline, episode.local_deadline,
                            episode.outer_ros_deadline, episode.local_ros_deadline)
    c.model_digest = episode.model.digest
    c.wire = deepcopy(fixture['wire_plan'])
    c.reference = deepcopy(fixture['wire_reference'])

    def audit_for(domain, plan, reference):
        audit = deepcopy(fixture[domain + '_audit'])
        audit.update(model_sha256=episode.model.model_sha256,
                     scene_sha256=scene.digest, trajectory_sha256=wire_digest(plan),
                     bridge_start_joint_positions_rad=list(reference.positions))
        if domain == 'wire':
            bounds = commanded_reference_bounds(plan, reference, .5)
            audit['wire_reference_contract'] = bounds
            audit['following_support']['joint_error_bounds_rad'] = bounds['joint_error_bounds_rad']
        return audit

    def wire_proof(plan):
        clock.advance(1., label='full_path_proof_wire')
        return audit_for('wire', plan, c.reference)

    def physical_proof(plan, reference):
        clock.advance(1., label='full_path_proof_physical')
        return audit_for('physical', plan, reference)

    def physical_revalidate(plan, audit):
        c.live.append(('physical', clock.ros))
        clock.advance(.1, label='live_physical_revalidate')
        count = sum(kind == 'physical' for kind, _ in c.live)
        if fault == 'post_arm_delay' and count == 2:
            clock.advance(3., label='injected_post_arm_delay')
        if fault == 'owner_before_arm' and count == 1:
            origin['identity'] = 'different-owner'
        if fault == 'owner_after_arm' and count == 2:
            origin['identity'] = 'different-owner'
        # Real owner/deadline predicate runs again after simulated blocking work.
        episode.check()
        assert wire_digest(plan) == audit['trajectory_sha256']

    planner = object.__new__(MoveItPlanner)  # Avoid constructor transport setup.
    planner.controller_reference_guard_required = True
    planner.observation_path_guard_required = True
    planner.observation_path_validator = wire_proof
    node._observation_controller_hold = lambda names: deepcopy(c.reference)
    episode.install(planner, physical_prove=physical_proof,
                    physical_revalidate=physical_revalidate)
    c.planner = planner

    class TimedPeer(R26Peer):
        def __call__(self, request):
            clock.advance(.05, label=self.name + '_operation_' + str(request.operation))
            if (fault == 'arm_transport_delay' and self.name == 'hardware'
                    and request.operation == PhysicalReferenceLease.ARM):
                clock.advance(3., label='injected_hardware_arm_delay')
            return super().__call__(request)

    peers = {path: TimedPeer(name, clock, c.events) for path, name in (
        ('/alicia_d/physical_reference', 'driver'),
        ('/bessica_d_hw_interface/physical_reference', 'hardware'))}
    c.peers = peers

    def wait_for_service(path, timeout):
        assert path in peers and timeout == 2.
        c.waits.append(path)
        clock.advance(.05, label='simulated_service_discovery')

    def service_proxy(path, *args, **kwargs):
        assert path in peers
        return peers[path]

    monkeypatch.setattr(rospy, 'wait_for_service', wait_for_service)
    monkeypatch.setattr(rospy, 'ServiceProxy', service_proxy)

    def packet(stamp, frame, positions, measured=False):
        return NS(header=Header(stamp=rospy.Time(stamp // 10**9, stamp % 10**9),
                                frame_id=frame),
                  name=list(episode_module.ARM_NAMES) + (['right_finger'] if measured else []),
                  position=list(positions) + ([sample['accepted_gripper_opening_m']] if measured else []))

    def source_snapshot(fk, epoch, current_context, *, context_validator):
        context_validator()
        clock.advance(.05, label='simulated_fresh_stationary_snapshot')
        # Explicit NEW simulated packets; no real recorded packet is restamped.
        sdk_packets = [packet(clock.ros - age, 'sdk_transmitted',
            episode.model.source_sdk_positions_rad)
            for age in (450_000_000, 340_000_000, 230_000_000, 120_000_000, 10_000_000)]
        accepted_packets = [packet(clock.ros - age, 'sdk_measured',
            episode.model.source_accepted_positions_rad, True)
            for age in (451_000_000, 341_000_000, 231_000_000, 121_000_000, 11_000_000)]
        value = stationary_following_error(fk, sdk_packets, accepted_packets,
            now_sec=clock.ros * 1e-9, epoch_ns=epoch)
        stamp = clock.ros - 2_000_000
        node._trajectory_controller_state = NS(header=Header(
            stamp=rospy.Time(stamp // 10**9, stamp % 10**9)))
        c.samples.append(deepcopy(value))
        context_validator()
        return value

    node._endpoint_following_snapshot = source_snapshot

    def prepare(lease):
        c.original_lease_deadlines = (lease.outer_deadline, lease.local_deadline,
            lease.template.deadline_ns, lease.template.episode_deadline_ns)
        for peer in peers.values():
            peer.lease = lease
        node._physical_reference_lease = lease
        lease.prepare()
        lease.commit()

    node._prepare_physical_reference_lease = prepare

    def live_wire_revalidate(plan, audit):
        c.live.append(('wire', clock.ros))
        clock.advance(.1, label='live_wire_revalidate')
        if fault == 'pre_arm_delay':
            clock.advance(4., label='injected_pre_arm_delay')
        elif fault == 'insufficient_monotonic_remaining':
            clock.advance(45., label='injected_monotonic_skew', ros=False)
        elif fault == 'ros_deadline_expired':
            clock.advance((episode.local_ros_deadline - clock.ros + 1) * 1e-9,
                          label='injected_ros_expiry', mono=False)
        episode.check()
        assert wire_digest(plan) == audit['trajectory_sha256']

    def live_reference(names):
        c.live.append(('reference', clock.ros))
        clock.advance(.05, label='live_controller_reference')
        reference = deepcopy(c.reference)
        if fault == 'live_reference_changed':
            reference.positions = (reference.positions[0] + .001,) + reference.positions[1:]
        return reference

    planner.observation_submission_revalidate = live_wire_revalidate
    planner.controller_reference_provider = live_reference
    planner.observation_execution_authorized = lambda: origin['identity'] == 'synthetic-r28-owner'

    def publish(envelope):
        c.published.append(deepcopy(envelope))
        c.publish_times.append((clock.ros, clock.mono))
        for peer in peers.values():
            peer.phase = PhysicalReferenceLease.EXECUTING

    manager = NS(send_goal_fn=publish)
    manager.register_send_goal_fn = lambda fn: setattr(manager, 'send_goal_fn', fn)
    client = NS(action_client=NS(manager=manager,
        pub_cancel=NS(publish=lambda value: c.cancelled.append(deepcopy(value)))))

    def send_goal(goal):
        c.send_calls += 1
        envelope = FollowJointTrajectoryActionGoal(header=Header(stamp=clock.stamp()),
            goal_id=GoalID(id='r28-exact-synthetic-action', stamp=clock.stamp()), goal=deepcopy(goal))
        if fault == 'action_position_changed':
            values = list(envelope.goal.trajectory.points[-1].positions)
            values[0] += 1e-9
            envelope.goal.trajectory.points[-1].positions = values
        elif fault == 'action_start_changed':
            envelope.goal.trajectory.header.stamp.nsecs += 1
        elif fault == 'action_time_changed':
            envelope.goal.trajectory.points[-1].time_from_start.nsecs += 1
        manager.send_goal_fn(envelope)  # Original executor installs armed_send here.

    def wait_for_result(duration):
        assert duration.to_sec() == .05
        envelope = c.published[-1]
        finish = (envelope.goal.trajectory.header.stamp.to_nsec()
                  + envelope.goal.trajectory.points[-1].time_from_start.to_nsec())
        clock.advance(max(0., (finish - clock.ros) * 1e-9), label='simulated_action_completion')
        for peer in peers.values():
            peer.goal_terminal = True
        return True

    client.send_goal = send_goal
    client.wait_for_result = wait_for_result
    client.get_result = lambda: NS(error_code=0, SUCCESSFUL=0, error_string='simulated terminal')
    client.get_state = lambda: 3
    client.cancel_goal = lambda: pytest.fail('must never cancel an unrelated action handle')
    hold = NS(get_num_connections=lambda: 1, publish=lambda value: c.holds.append(deepcopy(value)))
    executor = ContractedTrajectoryExecutor(client, hold, clock=clock.now)
    planner.observation_trajectory_executor = executor
    c.manager, c.original_send, c.executor = manager, publish, executor
    if fault == 'optional_wire_changed':
        provider = planner.observation_physical_reference_provider

        def changed_wire(plan, audit, reference):
            submission = provider(plan, audit, reference)
            values = list(plan.joint_trajectory.points[-1].positions)
            values[0] += 1e-9
            plan.joint_trajectory.points[-1].positions = values
            return submission

        planner.observation_physical_reference_provider = changed_wire
    return c


def dispatch(c):
    c.wire = c.planner.observation_trajectory_schedule(c.wire)
    c.scheduled_start = c.wire.joint_trajectory.header.stamp.to_nsec()
    c.frozen_wire = message_bytes(c.wire)
    c.frozen_physical = message_bytes(physical_plan_from_wire(c.wire, c.episode.model))
    c.planner._last_observation_path_audit = c.planner.observation_path_validator(c.wire)
    evidence = dict(reference=deepcopy(c.reference),
                    joint_names=tuple(c.wire.joint_trajectory.joint_names),
                    trajectory_sha256=wire_digest(c.wire),
                    limits=c.planner._controller_reference_velocity_limits(c.wire.joint_trajectory.joint_names))
    try:
        c.result = c.planner._execute_observation_contract(c.wire, evidence, c.episode.model)
    except ValueError as exc:
        c.error = exc
    c.at_return = (c.clock.ros, c.clock.mono)
    return c


def assert_frozen(c):
    e = c.episode
    assert c.wire.joint_trajectory.header.stamp.to_nsec() == c.scheduled_start
    assert (e.outer_deadline, e.local_deadline, e.outer_ros_deadline,
            e.local_ros_deadline) == c.original_deadlines
    assert e.model.digest == c.model_digest
    assert e.lease.template.deadline_ns == e.outer_ros_deadline
    assert e.lease.template.episode_deadline_ns == e.local_ros_deadline
    assert e.lease.local_deadline == pytest.approx(e.local_deadline)
    assert (e.lease.outer_deadline, e.lease.local_deadline, e.lease.template.deadline_ns,
            e.lease.template.episode_deadline_ns) == c.original_lease_deadlines
    assert message_bytes(e.lease.contract.wire_plan()) == c.frozen_wire
    assert message_bytes(e.lease.contract.physical_plan()) == c.frozen_physical
    assert c.manager.send_goal_fn is c.original_send and not c.executor.active
    assert not c.cancelled and not c.holds


def arm_requests(c):
    return [(name, request) for name, op, request in c.events if op == PhysicalReferenceLease.ARM]


def test_r28_same_start_and_cost_model_cold_rejects_warm_reaches_original_send_hook(monkeypatch):
    with monkeypatch.context() as cold_patch:
        cold = dispatch(build_case(cold_patch, cached=False))
    with monkeypatch.context() as warm_patch:
        warm = dispatch(build_case(warm_patch, cached=True))
    assert str(cold.error) == 'PHYSICAL_ACTION_START_OR_DEADLINE_INVALID'
    assert cold.at_return[0] >= cold.scheduled_start
    assert cold.send_calls == 1 and not cold.published and not arm_requests(cold)
    assert Counter(cold.geometry) == {'wire': 7, 'physical': 9}
    assert warm.error is None and warm.result[0] is True
    assert warm.send_calls == len(warm.published) == 1
    assert Counter(warm.geometry) == {'wire': 1, 'physical': 3}
    assert warm.publish_times[0][0] < warm.scheduled_start
    assert cold.scheduled_start == warm.scheduled_start
    assert cold.frozen_wire == warm.frozen_wire and cold.frozen_physical == warm.frozen_physical
    assert cold.original_deadlines == warm.original_deadlines
    assert cold.episode.evidence['schedule'] == warm.episode.evidence['schedule']
    assert warm.episode.evidence['schedule']['proof_measurement_sec'] == 2.
    assert warm.episode.evidence['schedule']['start_lead_sec'] == 6.
    for c in (cold, warm):
        assert_frozen(c)
        assert len(c.waits) == 2 and len(c.samples) == 1
        assert c.episode.lease.source_admission['passed'] is True
        assert c.episode.lease.source_admission['source_snapshot_used'] is True
        assert [kind for kind, _ in c.live[:2]] == ['wire', 'reference']
    assert [kind for kind, _ in warm.live] == ['wire', 'reference', 'physical', 'physical']
    assert [kind for kind, _ in cold.live] == ['wire', 'reference', 'physical']
    assert [(name, op) for name, op, _ in warm.events[:7]] == [
        ('driver', 1), ('hardware', 1), ('driver', 2), ('hardware', 2),
        ('hardware', 3), ('driver', 0), ('driver', 3)]
    envelope = warm.published[0]
    assert [name for name, _ in arm_requests(warm)] == ['hardware', 'driver']
    for _, request in arm_requests(warm):
        assert message_bytes(request.action_goal) == message_bytes(envelope)
        assert message_bytes(request.wire_trajectory) == message_bytes(
            warm.episode.lease.contract.wire_plan().joint_trajectory)
    assert message_bytes(envelope.goal.trajectory) == message_bytes(
        warm.episode.lease.contract.physical_plan().joint_trajectory)
    assert envelope.goal.trajectory.header.stamp.to_nsec() == warm.scheduled_start


@pytest.mark.parametrize('fault,expected,arms', [
    ('pre_arm_delay', 'PHYSICAL_ACTION_START_OR_DEADLINE_INVALID', 0),
    ('post_arm_delay', 'PHYSICAL_ACTION_START_OR_DEADLINE_INVALID', 2),
    ('arm_transport_delay', 'PHYSICAL_ACTION_ARM_NOT_BEFORE_START', 2),
    ('insufficient_monotonic_remaining', 'PHYSICAL_ACTION_START_OR_DEADLINE_INVALID', 0),
    ('ros_deadline_expired', 'PHYSICAL_EPISODE_AUTHORITY_OR_DEADLINE_CHANGED', 0),
    ('owner_before_arm', 'PHYSICAL_EPISODE_AUTHORITY_OR_DEADLINE_CHANGED', 0),
    ('owner_after_arm', 'PHYSICAL_EPISODE_AUTHORITY_OR_DEADLINE_CHANGED', 2),
])
def test_r28_warm_proof_never_bypasses_live_time_or_owner(monkeypatch, fault, expected, arms):
    c = dispatch(build_case(monkeypatch, fault=fault))
    assert str(c.error) == expected
    assert not c.published and len(arm_requests(c)) == arms
    assert_frozen(c)
    if fault == 'insufficient_monotonic_remaining':
        # The start is still in the future and the lease has not expired;
        # its original monotonic remainder cannot cover completion + stop.
        assert c.clock.ros < c.scheduled_start
        assert c.clock.mono < c.episode.lease.local_deadline


@pytest.mark.parametrize('fault', ['action_position_changed', 'action_start_changed', 'action_time_changed'])
def test_r28_warm_contract_does_not_authorize_changed_action_bytes(monkeypatch, fault):
    c = dispatch(build_case(monkeypatch, fault=fault))
    assert str(c.error) == 'PHYSICAL_ACTION_ENVELOPE_CHANGED_OR_REPLAYED'
    assert c.send_calls == 1 and not c.published and not arm_requests(c)
    assert_frozen(c)


def test_r28_warm_contract_checks_optional_current_wire_before_action_build(monkeypatch):
    c = dispatch(build_case(monkeypatch, fault='optional_wire_changed'))
    assert str(c.error) == 'PHYSICAL_PROOF_TRAJECTORY_CHANGED'
    assert c.send_calls == 0 and not c.published and not arm_requests(c)
    assert_frozen(c)


def test_r28_warm_proof_still_rereads_original_controller_reference(monkeypatch):
    c = dispatch(build_case(monkeypatch, fault='live_reference_changed'))
    assert 'controller reference changed after speed proof' in str(c.error)
    assert c.send_calls == 0 and not c.published and not arm_requests(c)
    assert_frozen(c)


@pytest.mark.parametrize('clock_kind', ['ros', 'monotonic'])
def test_r28_original_schedule_rejects_insufficient_completion_budget(monkeypatch, clock_kind):
    c = build_case(monkeypatch, short_budget=clock_kind)
    with pytest.raises(ValueError, match='PHYSICAL_SCHEDULE_EXCEEDS_ORIGINAL_DEADLINE'):
        c.planner.observation_trajectory_schedule(c.wire)
    assert c.episode.lease is None and not c.events and not c.published
    assert (c.episode.outer_deadline, c.episode.local_deadline,
            c.episode.outer_ros_deadline, c.episode.local_ros_deadline) == c.original_deadlines
