"""Mock boundary contracts, never physical motion or complete-task evidence.

The service/cancellation fixture provides no accepted feedback or successful
actuation status. The encoder fixture uses explicitly constructed Mock samples
only to reject a false stopped-speed completion. A real mj_step trial must
establish all positive motion/lease predicates itself.
"""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation.inprocess_transport import InProcessTransport
from simulation_validation.virtual_execution import VirtualExecution,LocalActionClient,ACTION,ARM


def parameters():
    # Synthetic software interface fixture, not a hardware configuration.
    params={
        '/gui/joint_direct_mode':False,
        '/robot/strict_execution_max_joint_velocity_rad_s':.3,
        '/alicia_controller/stop_trajectory_duration':.5,
        '/alicia_controller/state_publish_rate':50.,
        '/alicia_controller/action_monitor_rate':20.,
        '/alicia_d_driver_node/command_rate_hz':50.,
        '/alicia_d_driver_node/command_keepalive_rate_hz':10.,
        '/alicia_controller/constraints/goal_time':8.,
        '/alicia_controller/constraints/stopped_velocity_tolerance':.03,
        '/gripper/open_wait_sec':1.,'/gripper/simple_close_wait_sec':.8,
        '/robot_description':'<robot name="mock">'+''.join(
            '<joint name="%s" type="revolute"><limit lower="-2" upper="2"/></joint>'%n
            for n in ARM)+'</robot>',
    }
    for name in ARM:
        params['/alicia_controller/constraints/'+name+'/trajectory']=.12
        params['/alicia_controller/constraints/'+name+'/goal']=.035
    return params


def goal(bus,delta=.01):
    from control_msgs.msg import FollowJointTrajectoryGoal
    from simulation_validation.virtual_execution import point
    result=FollowJointTrajectoryGoal();result.trajectory.joint_names=list(ARM)
    for seconds,value in ((0.,0.),(1.,delta)):
        p=point([value]*6);p.time_from_start=bus.rospy.Duration.from_sec(seconds)
        result.trajectory.points.append(p)
    return result


def test_actual_original_double_services_and_exact_action_cancellation_without_motion(tmp_path):
    from alicia_d_driver.srv import SetPhysicalReference,SetPhysicalReferenceRequest
    from control_msgs.msg import FollowJointTrajectoryAction
    from actionlib_msgs.msg import GoalID
    from trajectory_msgs.msg import JointTrajectory
    params=parameters();bus=InProcessTransport(params,10_000_000_000).install()
    driver=SimpleNamespace(acquired=False)
    execution=VirtualExecution(bus,params,tmp_path/'mock_execution',driver,[0.]*6+[-.0225,.0225],.002)
    try:
        bus.drain()
        for endpoint in ('/alicia_d/physical_reference','/bessica_d_hw_interface/physical_reference'):
            with bus.node('/untrusted_test_caller'):
                request=SetPhysicalReferenceRequest();request.operation=request.PREPARE
                request._connection_header={'callerid':'/motion_gateway'}
                rejected=bus.rospy.ServiceProxy(endpoint,SetPhysicalReference)(request)
            assert not rejected.success and rejected.code=='REFERENCE_MUTATION_CALLER_REJECTED'
            assert not rejected.state.evidence_valid
            with bus.node('/motion_gateway'):
                request=SetPhysicalReferenceRequest();request.operation=request.QUERY
                query=bus.rospy.ServiceProxy(endpoint,SetPhysicalReference)(request)
            assert query.success and query.code=='LEGACY' and not query.state.evidence_valid
            assert not query.state.stationary and not query.state.pending_complete
        with bus.node('/motion_gateway'):
            request=SetPhysicalReferenceRequest();request.operation=request.PREPARE
            rejected=bus.rospy.ServiceProxy('/alicia_d/physical_reference',SetPhysicalReference)(request)
        # The original ROS callback requires the exact source sample to exist
        # before it can invoke the pure kernel's stationary admission check.
        assert not rejected.success and rejected.code=='REFERENCE_SOURCE_SAMPLE_NOT_RETAINED'

        with bus.node('/motion_gateway'):
            client=LocalActionClient(execution,ACTION,FollowJointTrajectoryAction)
            client.send_goal(goal(bus))
        bus.drain()
        assert client.get_state()==1 and client.get_result() is None
        # Advancing a transport clock alone must never create actual physics,
        # measured feedback, a controller completion or a fake successful ACK.
        bus.advance(bus.now_ns+2_000_000_000,run_timers=False)
        assert execution.status()['measured_physics_steps']==0
        assert client.get_state()==1 and client.get_result() is None
        client.cancel_goal();bus.drain()
        assert client.get_state()==2 and client.get_result().error_code==0
        assert execution.status()['successful_trajectory_goals']==0
        assert execution.last_feedback is None and execution.write_stamp==0
        assert execution.curve is not None and execution.curve.duration==.5
        # Exact cancellation is an action transition, never a motion-success
        # result; the unchanged dual reference observers consumed its real wire.
        for endpoint in ('/alicia_d/physical_reference','/bessica_d_hw_interface/physical_reference'):
            with bus.node('/motion_gateway'):
                request=SetPhysicalReferenceRequest();request.operation=request.QUERY
                query=bus.rospy.ServiceProxy(endpoint,SetPhysicalReference)(request)
            assert not query.state.evidence_valid and query.state.phase==query.state.LEGACY

        with bus.node('/untrusted_test_caller'):
            bad=LocalActionClient(execution,ACTION,FollowJointTrajectoryAction);bad.send_goal(goal(bus))
        bus.drain()
        assert bad.get_state()==5 and bad.get_result().error_code<0
        assert 'owner' in bad.get_result().error_string
        # Duplicate upstream gripper goals must not extend the original wait.
        # No feedback or actuator write is supplied in this negative fixture.
        from sensor_msgs.msg import JointState
        command=JointState();command.header.stamp=bus.rospy.Time.now();command.header.frame_id='motion_gateway'
        command.name=list(ARM)+['right_finger'];command.position=[0.]*6+[.04]
        with bus.node('/motion_gateway'):
            publisher=bus.publisher('/joint_commands',JointState);publisher.publish(command)
        bus.drain();started=execution.gripper_start;coefficients=execution.gripper_curve
        bus.advance(bus.now_ns+100_000_000,run_timers=False)
        command.header.stamp=bus.rospy.Time.now();publisher.publish(command);bus.drain()
        assert execution.gripper_start==started and execution.gripper_curve is coefficients
        # No physics-state handle exists in the transport.
        assert not hasattr(execution,'model') and not hasattr(execution,'data')
        assert not execution.status()['complete_task_ready']
    finally:
        execution.close(restore=True);bus.close()


def test_spline_sampling_and_noetic_stop_never_need_physics_state():
    from simulation_validation.virtual_execution import sampled,point
    from simulation_validation.trajectory_component import SourceSpline
    from moveit_msgs.msg import RobotTrajectory
    import rospy
    plan=RobotTrajectory();plan.joint_trajectory.joint_names=list(ARM)
    end=point([.01]*6);end.time_from_start=rospy.Duration.from_sec(2.)
    plan.joint_trajectory.points=[point([0.]*6),end]
    curve=SourceSpline(plan,point([0.]*6),dict.fromkeys(ARM,.02))
    q,v,a=sampled(curve,1.)
    np.testing.assert_allclose(q,[.005]*6,atol=1e-12)
    np.testing.assert_allclose(v,[.009375]*6,atol=1e-12)
    np.testing.assert_allclose(a,[0.]*6,atol=1e-12)
    with pytest.raises(ValueError):sampled(curve,-1.)


def test_original_stop_from_moving_desired_preserves_velocity_and_bound():
    from simulation_validation.virtual_execution import StoppingCurve,point,sampled
    curve=StoppingCurve(point([.1]*6,[.02]*6,[.03]*6),.5,dict.fromkeys(ARM,.03))
    np.testing.assert_allclose(sampled(curve,0.)[0],[.1]*6,atol=1e-12)
    np.testing.assert_allclose(sampled(curve,0.)[1],[.02]*6,atol=1e-12)
    assert np.all(curve.final>.1)
    assert not sampled(curve,.5)[1].any()
    assert max(np.max(np.abs(sampled(curve,t)[1])) for t in np.linspace(0.,.5,101))<=.03
    with pytest.raises(ValueError,match='speed limit'):
        StoppingCurve(point([.1]*6,[.04]*6),.5,dict.fromkeys(ARM,.03))


def test_runtime_sources_have_no_physical_state_setters():
    # A structural boundary assertion complements the actual writer receipt
    # and mj_step tests; it is not a simulation success criterion.
    import ast
    import simulation_validation.virtual_execution as module
    tree=ast.parse(Path(module.__file__).read_bytes())
    for node in ast.walk(tree):
        if isinstance(node,(ast.Assign,ast.AugAssign,ast.AnnAssign)):
            targets=node.targets if isinstance(node,ast.Assign) else [node.target]
            for target in targets:
                for part in ast.walk(target):
                    assert not (isinstance(part,ast.Attribute) and part.attr in ('qpos','qvel','xfrc_applied','qfrc_applied'))


def test_sdk_encoder_empty_wire_velocity_keeps_independent_physical_stop_check(tmp_path):
    """Mock high speed at the endpoint cannot become a successful action."""
    import threading
    from copy import deepcopy
    from sensor_msgs.msg import JointState
    from control_msgs.msg import (JointTrajectoryControllerState,
        FollowJointTrajectoryActionGoal,FollowJointTrajectoryActionResult)
    from simulation_validation.virtual_feedback import VirtualFeedback
    from simulation_validation.test_virtual_feedback import encoder_parameters
    from simulation_validation.virtual_execution import point
    params=encoder_parameters();bus=InProcessTransport(params,1_000_000_000).install()
    output=tmp_path/'mock_encoder_stop';output.mkdir()
    driver=VirtualFeedback(bus,params,output,'mock-encoder-stop-only','0'*64,measurement_model='sdk_encoder')
    driver.external_command_commit=True
    execution=VirtualExecution.__new__(VirtualExecution)
    execution.bus=bus;execution.driver=driver;execution.epoch=1_000_000_000
    execution.lock=threading.RLock();execution.condition=threading.Condition(execution.lock)
    execution.last_feedback=None;execution.last_feedback_velocity=None;execution.last_feedback_physical_step=None
    events=[];execution._event=lambda event,**kw:events.append(dict(event=event,**kw))
    source_samples=[];controller_samples=[]
    bus.subscriber('/alicia_d/accepted_joint_states',JointState,source_samples.append)
    bus.subscriber('/alicia_d/accepted_joint_states',JointState,execution._feedback)
    execution.state_pub=bus.publisher('/mock_controller/state',JointTrajectoryControllerState)
    execution.hand_state_pub=bus.publisher('/mock_hand/state',JointTrajectoryControllerState)
    execution.result_pub=bus.publisher('/mock_controller/result',FollowJointTrajectoryActionResult)
    bus.subscriber('/mock_controller/state',JointTrajectoryControllerState,controller_samples.append)
    try:
        raw=np.array([.123456]*6+[-.0225,.0225]);speed=np.array([.1]*6+[0.,0.])
        for index in range(1,5):
            stamp=1_000_000_000+index*100_000_000;bus.advance(stamp,run_timers=False)
            driver.observe(raw,speed,stamp,index,raw);bus.drain()
        assert not source_samples[-1].velocity and not execution.last_feedback.velocity
        assert np.array_equal(execution.last_feedback_velocity,np.r_[speed[:6],0.])
        assert execution.last_feedback_physical_step==4
        assert events[-1]['sdk_velocity_present'] is False
        bad=deepcopy(source_samples[-1]);bad._connection_header={'callerid':'/not_the_driver'}
        with pytest.raises(ValueError,match='caller provenance'):execution._feedback(bad)
        bad=deepcopy(source_samples[-1]);bad.velocity=[0.]*7
        # genpy's deepcopy retains wire fields, not transport metadata. Bind
        # this constructed local fixture to the genuine-driver branch before
        # testing its next negative boundary; the runtime caller check stays.
        bad._connection_header={'callerid':'/alicia_d_driver_node'}
        with pytest.raises(ValueError,match='no velocity field'):execution._feedback(bad)
        bad=deepcopy(source_samples[-1]);bad.header.stamp=bus.rospy.Time.from_sec(1.41)
        bad._connection_header={'callerid':'/alicia_d_driver_node'}
        with pytest.raises(ValueError,match='exact accepted encoder'):execution._feedback(bad)

        envelope=FollowJointTrajectoryActionGoal();envelope.goal_id.id='mock-high-speed-endpoint'
        execution.active=envelope.goal_id.id
        execution.goals={execution.active:dict(state=1,result=None,envelope=envelope,
            start_ns=1_200_000_000,end_ns=1_300_000_000,
            tolerances=(np.full(6,.12),np.full(6,.035),np.full(6,.03),.5))}
        execution.desired=point(execution.last_feedback.position[:6])
        execution.reference=SimpleNamespace(tick=lambda:False)
        execution.parameters={};execution.requested_targets=raw;execution.command_velocity=np.zeros(8)
        execution.state_period=20_000_000;execution.last_state_pub=-1
        execution.status_period=50_000_000;execution.last_action_pub=bus.now_ns
        execution.write_step=4;execution.last_observed_step=3
        # These are constructed transport-owner counters in a Mock fixture,
        # not real physical writes or steps and never experiment evidence.
        execution.observe_step(.4,4);bus.drain()
        record=execution.goals[envelope.goal_id.id]
        assert record['state']==1 and record['result'] is None
        assert np.array_equal(controller_samples[-1].actual.velocities,speed[:6])
        # Position quantization did not provide a fake zero speed. The same
        # actual high-speed sample beyond the unchanged grace period aborts.
        bus.advance(1_900_000_000,run_timers=False)
        driver.observe(raw,speed,bus.now_ns,5,raw);bus.drain()
        execution.write_step=5;execution.last_action_pub=bus.now_ns
        execution.observe_step(.9,5);bus.drain()
        assert record['state']==4 and record['result'].error_code==-5
        assert events[-1]['independent_velocity_real_step']==5
        assert not any(r['state']==3 for r in execution.goals.values())
    finally:driver.close();bus.close()


def test_original_pure_kernel_expiry_and_cancel_keep_gates(tmp_path):
    """Constructed internal state tests only; no feedback or service success."""
    import subprocess
    from simulation_validation.isolation import WORKSPACE
    source=tmp_path/'mock_reference_expiry.cpp';binary=tmp_path/'mock_reference_expiry'
    source.write_text(r'''
#include <cassert>
#include "alicia_d_driver/physical_reference_contract.hpp"
using namespace alicia_d_driver;
int main(){
    // Explicit negative unit fixture. This is never exposed to a graph and
    // does not claim PREPARE/COMMIT, feedback, actuation or physical motion.
    auto fixture=[](){PhysicalReferenceContract c;c.phase=ReferencePhase::PREPARED;
        c.binding.issued=100;c.binding.deadline=1000;c.binding.episode_deadline=900;
        c.monotonic_deadline=10.;return c;};
    ReferenceEvidence absent;
    auto ros_expired=fixture();
    assert(!ros_expired.check({900,1.},absent).ok);
    assert(ros_expired.code=="REFERENCE_LEASE_EXPIRED" && ros_expired.gated());
    auto wall_expired=fixture();
    assert(!wall_expired.check({200,10.},absent).ok);
    assert(wall_expired.code=="REFERENCE_LEASE_EXPIRED" && wall_expired.gated());
    auto cancelled=fixture();cancelled.phase=ReferencePhase::EXECUTING;
    cancelled.goal.id="exact-mock-goal";cancelled.goal_observed=true;
    assert(cancelled.terminal("exact-mock-goal",2,0).ok);
    assert(cancelled.goal_terminal && cancelled.goal_status==2);
    assert(cancelled.phase==ReferencePhase::EXECUTING);
    assert(!cancelled.legacy_allowed()); // Cancellation cannot silently release the map.
    assert(!cancelled.terminal("exact-mock-goal",3,0).ok); // no later success fabrication
    assert(cancelled.phase==ReferencePhase::FAULT && cancelled.gated());
}
''')
    command=['g++','-std=c++14','-O2','-I'+str(WORKSPACE/'src/real-arm/alicia_d_driver/include'),
        str(source),'-o',str(binary)]
    built=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=30)
    (tmp_path/'compile.log').write_text(built.stdout)
    assert built.returncode==0,built.stdout
    ran=subprocess.run([str(binary)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=5)
    assert ran.returncode==0,ran.stdout
