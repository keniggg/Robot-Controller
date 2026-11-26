"""Recorded-wire and Mock admission checks only; no mj_step or motion success."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation.execution_speed_profile import GatewaySpeedProfiles
from simulation_validation.inprocess_transport import InProcessTransport
from simulation_validation.test_virtual_execution import parameters, goal
from simulation_validation.trajectory_component import ARM, SourceSpline
from simulation_validation.virtual_execution import VirtualExecution, LocalActionClient, ACTION, point, sampled
from simulation_validation.virtual_execution_reference import serialized

REPLAY = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
              'simulation_supplement_completion_20261109T041430Z/speed_profile_plan_r674')


@pytest.fixture
def recorded(tmp_path):
    from control_msgs.msg import FollowJointTrajectoryActionGoal
    from moveit_msgs.msg import RobotTrajectory
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    envelope = FollowJointTrajectoryActionGoal().deserialize((REPLAY/'original_action.bin').read_bytes())
    audit = json.loads((REPLAY/'original_audit.json').read_bytes())
    plan = RobotTrajectory(); plan.joint_trajectory = deepcopy(envelope.goal.trajectory)
    assert wire_digest(plan) == audit['trajectory_sha256']
    # The original bytes/audit are recorded; the detached planner/cache below
    # are explicitly constructed interface fixtures, not reconstructed authority.
    planner = MoveItPlanner.__new__(MoveItPlanner)
    planner.strict_execution_max_joint_velocity_rad_s = .08
    planner.strict_execution_joint_velocity_limits_rad_s = dict(audit['joint_velocity_limits_rad_s'])
    planner.controller_reference_guard_required = True
    planner.observation_path_guard_required = True
    planner._last_pose_plan = dict(plan=plan)
    planner._last_controller_reference_audit = deepcopy(audit)
    planner._last_observation_path_audit = dict(trajectory_sha256=audit['trajectory_sha256'])
    gateway = SimpleNamespace(planner=planner, _observation_planner=planner)
    params=parameters(); params['/robot/strict_execution_max_joint_velocity_rad_s']=.08
    for name in ('Joint3','Joint4','Joint6'):
        params['/robot/strict_execution_joint_velocity_limits_rad_s/'+name]=.02
    desired=point(audit['bridge_start_joint_positions_rad'])
    bus=InProcessTransport(params,envelope.goal_id.stamp.to_nsec()+2_000_000).install()
    execution=VirtualExecution(bus,params,tmp_path/'execution',SimpleNamespace(acquired=False),
                               list(desired.positions)+[-.0225,.0225],.002)
    execution.desired=deepcopy(desired)
    try:
        bus.drain()
        yield SimpleNamespace(bus=bus,execution=execution,envelope=envelope,audit=audit,
                              plan=plan,planner=planner,gateway=gateway,params=params,desired=desired)
    finally:
        execution.close(restore=True);bus.close()


def enable(r):
    r.execution.speed_profiles=GatewaySpeedProfiles(r.gateway,r.params)


def deliver(r, envelope=None):
    envelope=r.envelope if envelope is None else envelope
    with r.bus.node('/motion_gateway'):
        r.execution.bind_source_speed(envelope,'/motion_gateway')
    incoming=deepcopy(envelope);incoming._connection_header={'callerid':'/motion_gateway'}
    r.execution._goal(incoming)
    return r.execution.goals[incoming.goal_id.id]


def test_recorded_failure_replays_and_exact_original_map_passes_without_motion(recorded):
    r=recorded;before=serialized(r.envelope)
    with pytest.raises(ValueError,match='continuous speed exceeds limit'):
        r.execution._trajectory(r.envelope.goal.trajectory)
    enable(r);record=deliver(r)
    assert record['state']==1 and record['result'] is None
    profile=record['source_speed_profile']
    assert profile['limits']==r.audit['joint_velocity_limits_rad_s']
    assert profile['limits']['Joint3']==.04
    assert r.execution.curve_speed['Joint3']==.04 and r.execution.speed['Joint3']==.02
    assert r.execution.status()['measured_physics_steps']==0
    assert r.execution.status()['successful_trajectory_goals']==0
    assert serialized(r.envelope)==before and not r.execution.goal_speed_bindings
    reference=SourceSpline(r.plan,r.desired,r.audit['joint_velocity_limits_rad_s'])
    for t in np.linspace(0.,reference.duration,101):
        for a,b in zip(sampled(reference,t),sampled(r.execution.curve,t)):
            assert np.array_equal(a,b)


@pytest.mark.parametrize('change',['digest','cache','missing_audit','missing_cache'])
def test_stale_or_unbound_proof_cannot_raise_baseline(recorded,change):
    r=recorded;enable(r)
    if change=='digest':r.planner._last_controller_reference_audit['trajectory_sha256']='0'*64
    elif change=='cache':
        p=r.planner._last_pose_plan['plan'].joint_trajectory.points[-1]
        p.positions=list(p.positions);p.positions[0]+=.001
    elif change=='missing_audit':r.planner._last_controller_reference_audit=None
    else:r.planner._last_pose_plan=None
    record=deliver(r)
    assert record['state']==5 and 'continuous speed exceeds limit' in record['result'].error_string
    assert r.execution.curve_speed==r.execution.speed


@pytest.mark.parametrize('change',['limits','cad','unaccepted','guard','ceiling'])
def test_changed_or_unaccepted_source_proof_rejected_before_publication(recorded,change):
    r=recorded;enable(r)
    if change=='limits':r.planner.strict_execution_joint_velocity_limits_rad_s['Joint3']=.06
    elif change=='cad':r.planner._last_observation_path_audit['trajectory_sha256']='f'*64
    elif change=='unaccepted':r.planner._last_controller_reference_audit['required_time_scale']=2.
    elif change=='guard':r.planner.controller_reference_guard_required=False
    else:
        r.planner.strict_execution_max_joint_velocity_rad_s=.09
        r.planner.strict_execution_joint_velocity_limits_rad_s=dict.fromkeys(ARM,.09)
        r.planner._last_controller_reference_audit['joint_velocity_limits_rad_s']=dict.fromkeys(ARM,.09)
    with r.bus.node('/motion_gateway'),pytest.raises(ValueError):
        r.execution.bind_source_speed(r.envelope,'/motion_gateway')
    assert not r.execution.goal_speed_bindings and not r.execution.goals


def test_modified_envelope_and_unknown_caller_cannot_reuse_binding(recorded):
    r=recorded;enable(r)
    with pytest.raises(ValueError,match='caller'):
        r.execution.bind_source_speed(r.envelope,'/motion_gateway')
    with r.bus.node('/motion_gateway'):
        r.execution.bind_source_speed(r.envelope,'/motion_gateway')
    bad=deepcopy(r.envelope);p=bad.goal.trajectory.points[-1]
    p.positions=list(p.positions);p.positions[0]+=.001
    bad._connection_header={'callerid':'/motion_gateway'};r.execution._goal(bad)
    record=r.execution.goals[bad.goal_id.id]
    assert record['state']==5 and 'binding missing or changed' in record['result'].error_string
    assert not r.execution.goal_speed_bindings


def test_cancel_keeps_curve_bound_and_next_goal_returns_to_contact(recorded):
    from control_msgs.msg import FollowJointTrajectoryAction
    from actionlib_msgs.msg import GoalID
    r=recorded;enable(r);assert deliver(r)['state']==1
    r.execution.desired=point(r.desired.positions,[0.,0.,.03,0.,0.,0.])
    cancel=GoalID(id=r.envelope.goal_id.id);cancel._connection_header={'callerid':'/motion_gateway'}
    r.execution._cancel(cancel)
    assert r.execution.curve_speed['Joint3']==.04
    assert sampled(r.execution.curve,0.)[1][2]==.03
    assert not sampled(r.execution.curve,r.execution.curve.duration)[1].any()
    # New action has no matching original proof and cannot borrow the prior
    # 0.04 map, even though its caller is the same original gateway.
    r.execution.desired=point([0.]*6);r.gateway.planner=None
    with r.bus.node('/motion_gateway'):
        client=LocalActionClient(r.execution,ACTION,FollowJointTrajectoryAction)
        client.send_goal(goal(r.bus,delta=.02))
    r.bus.drain()
    assert client.get_state()==5 and 'continuous speed exceeds limit' in client.get_result().error_string
    assert r.execution.status()['successful_trajectory_goals']==0


def test_current_reference_must_still_pass_continuous_speed_check(recorded):
    r=recorded;enable(r)
    r.execution.desired.positions[2]+=1.
    record=deliver(r)
    assert record['state']==5 and 'continuous speed exceeds limit' in record['result'].error_string
    assert r.execution.active is None


@pytest.fixture
def mapped_original_proof():
    from test_r22_typed_client_independent import case,prepared
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from alicia_flexible_grasp.robot.observation_path_guard import validate_observation_trajectory_velocity,wire_digest
    c=prepared(case());c.lease.arm(c.envelope)
    planner=MoveItPlanner.__new__(MoveItPlanner)
    planner.strict_execution_max_joint_velocity_rad_s=.08
    planner.strict_execution_joint_velocity_limits_rad_s=dict.fromkeys(ARM,.04)
    planner.controller_reference_guard_required=True;planner.observation_path_guard_required=True
    wire=c.contract.wire_plan();reference=point(c.contract.wire_reference[0])
    planner._last_pose_plan=dict(plan=wire)
    planner._last_controller_reference_audit=validate_observation_trajectory_velocity(
        wire,reference,planner.strict_execution_joint_velocity_limits_rad_s,
        scheduled_start_ns=wire.joint_trajectory.header.stamp.to_nsec())
    planner._last_observation_path_audit=dict(trajectory_sha256=wire_digest(wire))
    gateway=SimpleNamespace(planner=planner,_physical_reference_lease=c.lease)
    provider=GatewaySpeedProfiles(gateway,{'/robot/strict_execution_max_joint_velocity_rad_s':.08})
    return SimpleNamespace(c=c,planner=planner,gateway=gateway,provider=provider)


def test_original_mapped_contract_carries_wire_speed_proof_to_exact_physical_action(mapped_original_proof):
    r=mapped_original_proof;before=serialized(r.c.envelope)
    profile=r.provider.capture(r.c.envelope,dict.fromkeys(ARM,.02))
    assert profile['kind']=='original_mapped_dual_reference_proof'
    assert profile['limits']==dict.fromkeys(ARM,.04)
    assert profile['mapped']['proof_sha256']==r.c.contract.proof_sha256
    assert serialized(r.c.envelope)==before


@pytest.mark.parametrize('fault',['unarmed','other_envelope','expired','changed_limits','changed_cad'])
def test_mapped_speed_metadata_rejects_missing_or_changed_source_authority(mapped_original_proof,fault):
    r=mapped_original_proof
    if fault=='unarmed':r.c.lease.armed_envelope=None
    elif fault=='other_envelope':r.c.lease.armed_envelope.goal_id.id+='wrong'
    elif fault=='expired':r.c.clock.mono=r.c.lease.local_deadline
    elif fault=='changed_limits':r.planner.strict_execution_joint_velocity_limits_rad_s['Joint3']=.05
    else:r.planner._last_observation_path_audit['trajectory_sha256']='0'*64
    with pytest.raises(ValueError):r.provider.capture(r.c.envelope,dict.fromkeys(ARM,.02))


def test_other_physical_curve_cannot_borrow_mapped_limits(mapped_original_proof):
    r=mapped_original_proof;envelope=deepcopy(r.c.envelope)
    p=envelope.goal.trajectory.points[-1];p.positions=list(p.positions);p.positions[0]+=.001
    profile=r.provider.capture(envelope,dict.fromkeys(ARM,.02))
    assert profile['kind']=='unchanged_contact_default' and profile['limits']==dict.fromkeys(ARM,.02)
