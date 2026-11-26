"""Draft: dynamic mapped handler with real CAD geometry and episode methods.

Run only with the parent-owned candidate import plugin and kernel isolation.
The planner, collision-service count and execution transport are boundary
doubles. The returned mock execution must retain no_motion_submitted=True.
No test here establishes native MoveIt/FCL, JTC, physics or hardware success.
The original geometry-bearing fixture is retained; source/controller messages
are explicitly constructed for this input contract, not new historical facts.
"""
from copy import deepcopy
import threading
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
import pytest
import rospy
from control_msgs.msg import JointTrajectoryControllerState
from trajectory_msgs.msg import JointTrajectoryPoint

from alicia_flexible_grasp.robot import contact_linear_compensation as linear
from alicia_flexible_grasp.robot import mapped_contact_execution as mapped_module
from alicia_flexible_grasp.robot.mapped_contact_execution import MappedContactEpisode
from alicia_flexible_grasp.robot.observation_path_guard import (
    ObservationPathError, validate_observation_trajectory, wire_digest,
)
from alicia_flexible_grasp.robot.stationary_following import ARM_NAMES, SDK_QUANTUM_RAD
from alicia_flexible_grasp.grasp.grasp_state_machine import GraspStages
from test_contact_linear_compensation import gateway_case


def mapped_handler_case(monkeypatch):
    """Compose existing recorded geometry with a constructed fresh JTC source.

    Only fixture row1 is used: its SDK and accepted starts are already exactly
    on the original SDK lattice. Do not quantize or move that path to make the
    test fit. A later physical run must supply the live driver/typed branch.
    """
    node, planner, plan, sample = gateway_case(monkeypatch, 1)
    sample = deepcopy(sample)
    counts = np.rint(np.asarray(sample['sdk_positions_rad'])/SDK_QUANTUM_RAD+2048)
    assert np.max(np.abs((counts-2048)*SDK_QUANTUM_RAD-sample['sdk_positions_rad'])) < 1e-10
    source_ns = plan.header.stamp.to_nsec()
    clock = NS(mono=100., ros=source_ns+100_000_000)
    epoch = source_ns-1_000_000_000
    stamp = clock.ros-10_000_000
    sample.update(epoch_ns=epoch, sdk_stamp_ns=stamp, accepted_stamp_ns=stamp,
        measurement_kind='stationary_sdk_following_not_executed_endpoint',
        stationary_window_start_ns=stamp-300_000_000, stationary_window_end_ns=stamp,
        sdk_sample_count=20, accepted_sample_count=20, opening_stamp_ns=stamp)
    # This is a sensor input boundary: values and freshness are declared, not
    # fed back from any simulated or real execution result.
    node._endpoint_following_snapshot = mock.Mock(side_effect=lambda *a, **k: deepcopy(sample))
    node._physical_reference_lease = None
    node._control_reference_epoch_ns = epoch
    node._driver_reference_sub = None
    state = JointTrajectoryControllerState()
    state.header.stamp = rospy.Time(stamp//10**9, stamp%10**9)
    state.joint_names = list(ARM_NAMES)
    state.desired = JointTrajectoryPoint(positions=list(sample['sdk_positions_rad']),
        velocities=[0.]*6, accelerations=[0.]*6)
    node._trajectory_controller_state = state
    node._observation_sync_hold_evidence = dict(names=tuple(ARM_NAMES),
        positions=tuple(sample['sdk_positions_rad']), end_sec=stamp/1e9)
    # Remove the old fixture's stub so the actual gateway JTC freshness,
    # stationary and completed-hold evidence checks are exercised.
    del node._observation_controller_hold
    context = node._pregrasp_context.return_value
    context.update(epoch=epoch, deadline=clock.mono+120., revocation=0,
        config={mapped_module.ENABLED_KEY: True,
            'unknown_contact_cartesian_compensation_enabled': True,
            'measured_endpoint_check_enabled': True},
        selection=dict(mode='unknown', strategy='observe_return', generation=1,
            stamp_ns=source_ns-1))
    # Exercise the actual original context-admission and validation methods;
    # inject task/actuation packets at their input boundary rather than return
    # a preapproved context or replace the authority predicates.
    del node._pregrasp_context
    del node._validate_pregrasp_context
    node._pregrasp_task_stage = GraspStages.APPROACH_TARGET
    node._observation_contexts = NS(active=True, blocked=False, revocation=0)
    node._observation_task_requires_inactive = False
    node._observation_task_connection_available = lambda: True
    node._command_reference_lock = threading.RLock()
    node._actuation_status = 'CONFIRMED: constructed test packet'
    node._actuation_received_sec = clock.ros/1e9
    session = dict(session_id='constructed-handler-session',
                   deadline_ns=clock.ros+180_000_000_000)
    node._observe_return_origin = dict(selection=deepcopy(context['selection']),
        epoch=epoch, revocation=0, model=context['model'], config=deepcopy(context['config']),
        scene=context['scene'], identity='constructed-handler-origin',
        deadline=clock.mono+180., view_session=session)
    node._validated_observe_return_view_session = lambda captured, value: value
    constraints = {name: dict(trajectory=.09, goal=.035) for name in ARM_NAMES}
    constraints.update(goal_time=1., stopped_velocity_tolerance=.03)
    original_get_param = linear.rospy.get_param
    params = {'/grasp': deepcopy(context['config']),
              '/grasp_mode/selection': deepcopy(context['selection']),
              '/robot_description': context['model'],
              '/robot/observation_tracking_contract_enabled': True,
              '/alicia_controller/constraints': constraints,
              '/alicia_controller/stop_trajectory_duration': .5}

    def get_param(key, default=None):
        if key in params:
            return deepcopy(params[key])
        return original_get_param(key, default)

    monkeypatch.setattr(rospy, 'get_param', get_param)
    monkeypatch.setattr(rospy, 'get_time', lambda: clock.ros/1e9)
    monkeypatch.setattr(rospy.Time, 'now', staticmethod(
        lambda: rospy.Time(clock.ros//10**9, clock.ros%10**9)))
    monkeypatch.setattr(mapped_module.time, 'monotonic', lambda: clock.mono)
    original_geometry = validate_observation_trajectory
    geometry_calls = []

    def geometry(*args, **kwargs):
        result = original_geometry(*args, **kwargs)
        geometry_calls.append(dict(trajectory_sha256=wire_digest(args[0]),
            reference=deepcopy(args[5]), audit=deepcopy(result)))
        return result

    monkeypatch.setattr(linear, 'validate_observation_trajectory', geometry)
    retimed = []

    def retime(trajectory):
        result = deepcopy(trajectory)
        # Legitimate t=0 path derivative. The original checker skips this point
        # for its received-command bridge; it must use the live desired hold.
        result.joint_trajectory.points[0].accelerations[0] = 2.4598346375151123e-5
        retimed.append(deepcopy(result))
        return result

    planner._retime_cartesian_plan = retime
    node._configure_controller_reference_guard = mock.Mock()
    node._synchronize_trajectory_controller_to_feedback = mock.Mock(return_value=(True, 'injected boundary'))
    # This replaces the planning-scene service only. It does not assert that
    # real environment collision geometry has been reconstructed.
    node._contact_mapped_scene_digest = lambda: context['scene'].digest
    planner.observation_trajectory_executor = object()
    dispatch = []

    def execute(*args, **kwargs):
        active_context = node._compensation_visual_context
        episode = active_context['physical_reference_episode']
        assert type(episode) is MappedContactEpisode
        assert callable(planner.observation_trajectory_schedule)
        assert callable(planner.observation_physical_reference_provider)
        planner.observation_path_validator(planner._last_pose_plan['plan'])
        kwargs['before_execute']()
        assert planner.observation_execution_authorized()
        dispatch.append(dict(trajectory_sha256=wire_digest(planner._last_pose_plan['plan']),
            original_deadline=episode.local_deadline, model_digest=episode.model.digest))
        return True, 'explicit no-transport execution boundary'

    planner._execute_cached_pose_plan = mock.Mock(side_effect=execute)
    return NS(node=node, planner=planner, plan=plan, sample=sample, context=context,
        clock=clock, geometry_calls=geometry_calls, retimed=retimed, dispatch=dispatch,
        state=state, params=params)


def test_dynamic_mapped_plan_then_cached_route_uses_real_geometry_and_live_provider(monkeypatch):
    c = mapped_handler_case(monkeypatch)
    callback = c.node.handle_contact_approach
    planned = callback(NS(plan=c.plan, execute=False))
    assert planned.success, planned.message
    c.context = c.node._contact_linear_cache['context']
    # Original admission captured its own context/deadline from the unchanged
    # source inputs; the fixture's prototype was never supplied as authority.
    assert c.context['pose_index'] == 1
    assert c.context['deadline'] <= c.clock.mono+120.
    episode = c.context['physical_reference_episode']
    assert type(episode) is MappedContactEpisode and not episode.finished
    assert len(c.geometry_calls) == 2
    assert len(c.retimed) == 2
    for path in c.retimed:
        assert path.joint_trajectory.points[0].accelerations[0] != 0.
    for result in c.geometry_calls:
        assert result['audit']['certified_minimum_clearance_m'] >= .003
        assert all(x == 0. for x in result['reference'].velocities+result['reference'].accelerations)
    cache_digest = wire_digest(c.node._contact_linear_cache['trajectory'])
    old = (episode.model.digest, episode.local_deadline, episode.outer_deadline,
           deepcopy(c.sample), wire_digest(c.plan))
    c.planner._execute_cached_pose_plan.assert_not_called()
    c.node._ensure_trajectory_controllers_started.assert_not_called()
    executed = callback(NS(plan=c.plan, execute=True))
    assert executed.success, executed.message
    assert len(c.geometry_calls) >= 3 and len(c.dispatch) == 1
    assert c.dispatch[0]['trajectory_sha256'] == cache_digest
    assert episode.finished and not episode.failed
    assert episode.evidence['no_motion_submitted'] is True
    assert episode.evidence['release_verified'] is False
    assert episode.lease is None and episode.submissions == []
    assert (episode.model.digest, episode.local_deadline, episode.outer_deadline,
            c.sample, wire_digest(c.plan)) == old
    assert c.node._contact_linear_cache is None
    assert c.node._compensation_visual_context is None
    assert not callback(NS(plan=c.plan, execute=True)).success
    assert len(c.dispatch) == 1


@pytest.mark.parametrize('fault', ('moving', 'stale', 'owner_epoch', 'owner_swap_during_read'))
def test_dynamic_mapped_plan_rejects_bad_live_reference_before_cache_or_dispatch(monkeypatch, fault):
    c = mapped_handler_case(monkeypatch)
    if fault == 'moving':
        c.state.desired.velocities[0] = 1e-12
    elif fault == 'stale':
        c.state.header.stamp = rospy.Time.from_sec((c.clock.ros-600_000_000)/1e9)
    else:
        original = c.node._observation_reference_for_domain

        def change_owner(*args):
            hold = original(*args)
            if fault == 'owner_epoch':
                c.node._control_reference_epoch_ns += 1
            else:
                active_context = c.node._compensation_visual_context
                c.node._physical_reference_lease = NS(model=active_context['physical_reference_episode'].model)
            return hold

        c.node._observation_reference_for_domain = change_owner
    response = c.node.handle_contact_approach(NS(plan=c.plan, execute=False))
    assert not response.success
    assert 'nominal_continuous_geometry' in response.message
    assert c.dispatch == [] and c.node._contact_linear_cache is None
    c.planner._execute_cached_pose_plan.assert_not_called()
    c.node._ensure_trajectory_controllers_started.assert_not_called()


@pytest.mark.parametrize('fault', ('moving', 'stale'))
def test_cached_mapped_route_rechecks_real_hold_before_execution_boundary(monkeypatch, fault):
    c = mapped_handler_case(monkeypatch)
    assert c.node.handle_contact_approach(NS(plan=c.plan, execute=False)).success
    c.context = c.node._contact_linear_cache['context']
    if fault == 'moving':
        c.state.desired.accelerations[0] = 1e-12
    else:
        c.state.header.stamp = rospy.Time.from_sec((c.clock.ros-600_000_000)/1e9)
    response = c.node.handle_contact_approach(NS(plan=c.plan, execute=True))
    assert not response.success
    assert c.dispatch == []
    assert c.node._contact_linear_cache is None
    assert c.context['physical_reference_episode'].failed is True


@pytest.mark.parametrize('index', (1, 2))
def test_original_legacy_handler_still_uses_its_existing_plan_and_cache_path(monkeypatch, index):
    node, planner, plan, _ = gateway_case(monkeypatch, index)
    callback = node.handle_contact_approach if index == 1 else node.handle_contact_grasp_pose
    planned = callback(NS(plan=plan, execute=False))
    assert planned.success, planned.message
    assert node._contact_linear_cache['context'].get('physical_reference_episode') is None
    executed = callback(NS(plan=plan, execute=True))
    assert executed.success, executed.message
    assert planner._execute_cached_pose_plan.call_count == 1
    assert not callback(NS(plan=plan, execute=True)).success

