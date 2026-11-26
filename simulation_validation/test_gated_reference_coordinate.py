"""Original lease + explicitly Mock transports; recorded wire is diagnostic only.

No accepted feedback, mj_step, real actuation or task success is manufactured.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
from simulation_validation.gated_reference_coordinate import GatedReferenceCoordinate
from simulation_validation.trajectory_component import ARM,SourceSpline
from simulation_validation.virtual_execution import VirtualExecution,point,sampled
from simulation_validation.virtual_execution_reference import serialized


@pytest.fixture
def constructed():
    from test_r22_typed_client_independent import case
    from trajectory_msgs.msg import JointTrajectory
    import rospy
    c=case();states=list(c.lease.prepare())
    gateway=NS(_physical_reference_lease=c.lease,_control_reference_epoch_ns=c.lease.model.epoch_ns)
    e=NS(speed_profiles=NS(gateway=gateway),reference=NS(snapshot_states=lambda:deepcopy(states)),
        written=np.array([0.]*6+[-.025,.025]),manual=False,active=None,
        bus=NS(now_ns=c.clock.ros,rospy=rospy),parameters={},
        desired=point(c.contract.wire_reference[0]),arm_limits=np.array([[-3.,3.]]*6),
        speed=dict.fromkeys(ARM,.02))
    msg=JointTrajectory(joint_names=list(ARM));end=point(c.contract.physical_reference[0])
    end.time_from_start=rospy.Duration.from_sec(.3);msg.points=[end]
    return NS(c=c,e=e,msg=msg,states=states,gateway=gateway)


def test_original_synthetic_lease_gated_reference_preserves_actual_wire_and_limits(constructed):
    r=constructed;before=serialized(r.msg)
    curve=GatedReferenceCoordinate.prepare(r.e,r.msg)
    assert curve is not None and curve.velocity_audit['required_time_scale']==1.
    assert max(abs(sampled(curve,.15)[1]))>.02
    for t in np.linspace(0.,.3,151):
        curve.check_step(r.e,float(t));curve.check_mapping(r.e,float(t),None)
    assert np.array_equal(r.e.written,curve.written) and serialized(r.msg)==before
    assert not hasattr(r.e,'model') and not hasattr(r.e,'data')
    with pytest.raises(ValueError,match='output opened'):curve.check_mapping(r.e,.15,r.e.written[:6])
    curve.check_mapping(r.e,.3,r.e.written[:6])
    with pytest.raises(ValueError,match='changes retained'):
        curve.check_mapping(r.e,.3,r.e.written[:6]+.003)


@pytest.mark.parametrize('fault',['no_lease','gate','phase','binding','epoch','stale','future',
    'sdk','pending','evidence','stationary','bias','owner','target','initial','velocity','acceleration','duration','active'])
def test_bad_transaction_is_rejected_without_motion(constructed,fault):
    r=constructed;s=r.states[1]
    if fault=='no_lease':r.gateway._physical_reference_lease=None
    elif fault=='gate':s.output_gated=False
    elif fault=='phase':s.phase=2
    elif fault=='binding':s.binding_id+='wrong'
    elif fault=='epoch':s.epoch_ns+=1
    elif fault=='stale':s.header.stamp=r.e.bus.rospy.Time.from_sec(9.)
    elif fault=='future':s.header.stamp=r.e.bus.rospy.Time.from_sec(11.)
    elif fault=='sdk':s.sdk_counts[0]+=1
    elif fault=='pending':s.pending_complete=False
    elif fault=='evidence':s.evidence_valid=False
    elif fault=='stationary':s.stationary=False
    elif fault=='bias':s.bias_rad=list(s.bias_rad);s.bias_rad[0]+=.001
    elif fault=='owner':r.gateway._control_reference_epoch_ns+=1
    elif fault=='target':r.msg.points[0].positions=list(r.msg.points[0].positions);r.msg.points[0].positions[0]+=.001
    elif fault=='initial':r.e.desired.positions[0]+=.001
    elif fault=='velocity':r.e.desired.velocities[0]=.001
    elif fault=='acceleration':r.msg.points[0].accelerations[0]=.001
    elif fault=='duration':r.msg.points[0].time_from_start=r.e.bus.rospy.Duration.from_sec(.6)
    elif fault=='active':r.e.active='old-action'
    before=r.e.written.copy()
    with pytest.raises(ValueError):GatedReferenceCoordinate.prepare(r.e,r.msg)
    assert np.array_equal(r.e.written,before)


@pytest.mark.parametrize('fault',['gate','owner','stale','written','expired'])
def test_live_fault_during_interpolation_is_rejected(constructed,fault):
    r=constructed;curve=GatedReferenceCoordinate.prepare(r.e,r.msg)
    if fault=='gate':r.states[0].output_gated=False
    elif fault=='owner':r.gateway._physical_reference_lease=None
    elif fault=='stale':r.e.bus.now_ns+=500000001
    elif fault=='written':r.e.written[0]+=.001
    else:r.c.clock.mono=r.c.lease.local_deadline
    with pytest.raises(ValueError):curve.check_step(r.e,.1)


def test_release_uses_original_retained_counts_not_a_new_physical_target(constructed):
    r=constructed;r.c.lease.release_counts=tuple(r.c.lease.template.baseline_sdk_counts)
    for s in r.states:s.phase=r.c.lease.RELEASE_PENDING
    r.e.desired=point(r.c.contract.physical_reference[0]);r.msg.points[0].positions=[0.]*6
    curve=GatedReferenceCoordinate.prepare(r.e,r.msg)
    assert np.array_equal(curve.final,[0.]*6)
    curve.check_mapping(r.e,.3,[0.]*6)


def test_physical_ordinary_trajectory_keeps_original_speed_rejection(constructed):
    from moveit_msgs.msg import RobotTrajectory
    r=constructed
    for s in r.states:s.phase=0;s.output_gated=False
    assert GatedReferenceCoordinate.prepare(r.e,r.msg) is None
    p=RobotTrajectory();p.joint_trajectory=deepcopy(r.msg)
    p.joint_trajectory.points.insert(0,deepcopy(r.e.desired))
    with pytest.raises(ValueError,match='continuous speed exceeds limit'):
        SourceSpline(p,r.e.desired,r.e.speed)


def test_mock_execution_keeps_coordinate_derivatives_out_of_actuator_commands(constructed,tmp_path):
    from simulation_validation.inprocess_transport import InProcessTransport
    from simulation_validation.test_virtual_execution import parameters
    r=constructed;params=parameters();bus=InProcessTransport(params,r.c.clock.ros).install()
    e=VirtualExecution(bus,params,tmp_path/'execution',NS(acquired=False),r.e.written,.002)
    original_snapshot=e.reference.snapshot_states;original_map=e.reference.map
    try:
        bus.drain();e.speed_profiles=r.e.speed_profiles;e.speed=dict(r.e.speed)
        e.reference.snapshot_states=lambda:deepcopy(r.states)
        e.reference.map=lambda q:(None,0)  # Explicit Mock gate, no hardware authority.
        r.msg._connection_header={'callerid':'/motion_gateway'}
        e._trajectory_command(r.msg)
        for i in range(152):
            bus.advance(e.epoch+i*2000000,run_timers=False);r.c.clock.ros=bus.now_ns
            r.c.clock.mono=100.+i*.002
            for s in r.states:s.header.stamp=bus.rospy.Time.now()
            target=e.next_command(i*.002,0)
            assert np.array_equal(target,r.e.written)
            assert not e.command_velocity.any()
            e.commit_written(target,i*.002,0)
        assert e.status()['measured_physics_steps']==0
        assert e.status()['successful_trajectory_goals']==0 and e.last_feedback is None
        assert np.array_equal(e.desired.positions,r.msg.points[0].positions)
    finally:
        e.reference.snapshot_states=original_snapshot;e.reference.map=original_map
        e.close(restore=True);bus.close()


def test_recorded_r957_coordinate_hold_reproduces_original_physical_speed_failure():
    from alicia_d_driver.msg import PhysicalReferenceState
    from control_msgs.msg import JointTrajectoryControllerState
    from trajectory_msgs.msg import JointTrajectory
    from moveit_msgs.msg import RobotTrajectory
    root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
    graph=root/'link_r955/experiments/gpu_render_task_r957/physics/production_graph'
    rows=json.loads((graph/'results.json').read_bytes())['publications']
    limits=json.loads((graph/'virtual_execution/configuration.json').read_bytes())['speed_limits_rad_s']
    row=next(x for x in rows if x['topic']=='/alicia_controller/command')
    raw=bytes.fromhex(row['bytes']);assert hashlib.sha256(raw).hexdigest()=='024aa7a531d6054f55ea964f5c6fdc7540c895015a815e3bcebd1939582386a7'
    msg=JointTrajectory().deserialize(raw)
    prior=[x for x in rows if x['topic']=='/alicia_controller/state' and x['delivery_ns']<=row['delivery_ns']]
    state=JointTrajectoryControllerState().deserialize(bytes.fromhex(prior[-1]['bytes']))
    plan=RobotTrajectory();plan.joint_trajectory=deepcopy(msg)
    plan.joint_trajectory.points.insert(0,deepcopy(state.desired))
    with pytest.raises(ValueError,match='continuous speed exceeds limit at bridge/Joint3'):
        SourceSpline(plan,state.desired,limits)
    for topic in ('/alicia_d/physical_reference_state','/bessica_d_hw_interface/physical_reference_state'):
        records=[x for x in rows if x['topic']==topic and x['delivery_ns']<=row['delivery_ns']]
        original=PhysicalReferenceState().deserialize(bytes.fromhex(records[-1]['bytes']))
        assert original.phase==original.PREPARED and original.output_gated
        assert original.evidence_valid and original.pending_complete and original.stationary
    assert serialized(msg)==raw


@pytest.mark.parametrize('duration',[.05,.3,.8,1.9])
@pytest.mark.parametrize('layout',['nested','flat'])
def test_original_configured_coordinate_duration_is_preserved(constructed,duration,layout):
    r=constructed;key='strict_execution_controller_sync_duration_sec'
    if layout=='nested':r.e.parameters={'/robot':{key:duration}}
    else:r.e.parameters={'/robot/'+key:duration}
    r.msg.points[0].time_from_start=r.e.bus.rospy.Duration.from_sec(duration)
    curve=GatedReferenceCoordinate.prepare(r.e,r.msg)
    assert curve.duration==r.msg.points[0].time_from_start.to_sec()
