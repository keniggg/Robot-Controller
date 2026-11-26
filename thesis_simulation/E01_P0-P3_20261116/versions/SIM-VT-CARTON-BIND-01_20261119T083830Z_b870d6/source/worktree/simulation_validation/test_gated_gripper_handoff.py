"""Independent arm/gripper scheduling over declared component fixtures.

Short cases use explicitly Mock mapping/lease inputs and no native ACKs. The
one native case uses the original two C++ endpoints and typed subscriptions
with a declared synthetic source schedule; it has zero mj_step and cannot
establish physical closure, measured motion or full-task success.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

from .gated_reference_coordinate import GatedReferenceCoordinate
from .quiesce_idle_drain_native_fixture import NativeQuiesceCase
from .test_gated_reference_coordinate import constructed
from .test_reference_write_barrier import original_codec
from .trajectory_component import ARM, SourceSpline
from .virtual_execution import VirtualExecution, point, sampled
from .virtual_execution_reference import serialized


def mock_execution(r, codec):
    """Minimal actual next_command object with labelled Mock transports only."""
    e = VirtualExecution.__new__(VirtualExecution)
    e.__dict__.update(r.e.__dict__)
    e.lock = threading.RLock(); e.epoch = r.c.lease.model.epoch_ns
    e.curve = GatedReferenceCoordinate.prepare(r.e, r.msg)
    e.curve_start = e.bus.now_ns+2_000_000
    e.curve_speed = dict(e.speed); e.targets = e.written.copy()
    e.requested_targets = e.written.copy(); e.command_velocity = np.zeros(8)
    e.gripper_curve = None; e.gripper_start = 0; e.gripper_goal = .05
    e.last_control_sample = -1; e.command_period = 20_000_000
    e.last_transmit = -1; e.keepalive_period = 100_000_000
    e.last_observed_step = 0; e.pending = None
    e.driver = NS(acquired=True,admit_command=lambda *_:True,quantize_command=codec)
    e.reference = NS(snapshot_states=lambda:deepcopy(r.states),
        map=lambda q:(e.written[:6].copy(),1),legacy=lambda:True)
    return e


def set_mock_time(r,e,stamp):
    e.bus.now_ns = stamp; r.c.clock.ros = stamp
    r.c.clock.mono = 100.+(stamp-10_000_000_000)*1e-9
    for state in r.states: state.header.stamp = e.bus.rospy.Time(stamp//10**9,stamp%10**9)


def gripper_command(e,gap):
    from sensor_msgs.msg import JointState
    msg = JointState(); msg.header.stamp = e.bus.rospy.Time(e.bus.now_ns//10**9,e.bus.now_ns%10**9)
    msg.header.frame_id = 'motion_gateway'; msg.name = list(ARM)+['right_finger']
    msg.position = e.written[:6].tolist()+[gap]
    msg._connection_header = {'callerid':'/motion_gateway'}
    return msg


def mock_gripper_curve(e):
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
    a = NS(positions=[.05],velocities=[0.],accelerations=[0.])
    b = NS(positions=[.02],velocities=[0.],accelerations=[0.])
    e.gripper_curve = (segment_coefficients(a,b,.8,1),.8)
    e.gripper_goal = .02


@pytest.mark.parametrize('gripper_age',[.0,.012,.15,.4,.8])
def test_mock_completed_coordinate_uses_arm_elapsed_with_independent_gripper_age(
        constructed,original_codec,gripper_age):
    r = constructed; e = mock_execution(r,original_codec)
    arm_elapsed = 1.43
    set_mock_time(r,e,e.curve_start+round(arm_elapsed*1e9))
    mock_gripper_curve(e); e.gripper_start = e.bus.now_ns-round(gripper_age*1e9)
    before = e.written[:6].copy()
    target = e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    assert isinstance(e.curve,GatedReferenceCoordinate)
    assert e.curve.duration == .3 and arm_elapsed > e.curve.duration
    np.testing.assert_array_equal(target[:6],before)
    np.testing.assert_array_equal(e.command_velocity[:6],[0.]*6)
    assert e.desired.positions == pytest.approx(e.curve.final.tolist())
    assert -.025 <= target[6] <= 0. <= target[7] <= .025
    assert not hasattr(e,'model') and not hasattr(e,'data')


@pytest.mark.parametrize('fault',['premature_wire','active_finger_change','completed_arm_change'])
def test_mock_original_coordinate_rejections_survive_independent_clocks(constructed,original_codec,fault):
    r = constructed; e = mock_execution(r,original_codec)
    elapsed = .10 if fault != 'completed_arm_change' else 1.43
    set_mock_time(r,e,e.curve_start+round(elapsed*1e9))
    mock_gripper_curve(e); e.gripper_start = e.bus.now_ns-12_000_000
    if fault == 'active_finger_change':
        e.written[-2:] = [-.024,.024]
    elif fault == 'completed_arm_change':
        e.written[0] += .004
    before = e.written.copy()
    with pytest.raises(ValueError,match='output opened before completion|actual held command changed'):
        e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    np.testing.assert_array_equal(e.written,before)
    assert e.pending is None


def test_mock_completed_coordinate_allows_changed_finger_command_but_retains_arm(constructed,original_codec):
    r = constructed; e = mock_execution(r,original_codec)
    set_mock_time(r,e,e.curve_start+1_430_000_000)
    e.written,_ = original_codec(np.r_[e.written[:6],[-.02,.02]])
    e.targets = e.written.copy()
    before = e.written.copy()
    target = e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    np.testing.assert_array_equal(target,before)
    assert not e.command_velocity.any()


def test_mock_completed_coordinate_still_rejects_changed_mapping_arm_words(constructed,original_codec):
    r = constructed; e = mock_execution(r,original_codec)
    set_mock_time(r,e,e.curve_start+1_430_000_000)
    wire = e.written[:6].copy(); wire[0] += .004
    e.reference.map = lambda q:(wire.copy(),1)  # Explicit invalid Mock mapping input.
    with pytest.raises(ValueError,match='completed mapping changes retained words'):
        e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    assert e.pending is None


def test_mock_completed_coordinate_keeps_original_finger_range_check(constructed,original_codec):
    r = constructed; e = mock_execution(r,original_codec)
    set_mock_time(r,e,e.curve_start+1_430_000_000)
    e.written[-2:] = [-.026,.026]
    with pytest.raises(ValueError,match='unchanged joint/aperture limits'):
        e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    assert e.pending is None


def test_mock_no_gripper_completed_coordinate_remains_retained(constructed,original_codec):
    r = constructed; e = mock_execution(r,original_codec)
    set_mock_time(r,e,e.curve_start+1_430_000_000)
    target = e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    np.testing.assert_array_equal(target,e.written)
    assert e.gripper_curve is None and not e.command_velocity.any()


@pytest.mark.parametrize('with_gripper',[False,True])
def test_mock_ordinary_arm_curve_keeps_original_sampling_and_velocity(constructed,original_codec,with_gripper):
    from moveit_msgs.msg import RobotTrajectory
    r = constructed; e = mock_execution(r,original_codec)
    plan = RobotTrajectory(); plan.joint_trajectory.joint_names = list(ARM)
    end = point([.01]*6); end.time_from_start = e.bus.rospy.Duration.from_sec(2.)
    plan.joint_trajectory.points = [point([0.]*6),end]
    e.speed_profiles = None
    e.curve = SourceSpline(plan,point([0.]*6),e.speed)
    set_mock_time(r,e,e.curve_start+600_000_000)
    e.reference.map = lambda q:(np.array(q,copy=True),1)
    if with_gripper:
        mock_gripper_curve(e); e.gripper_start = e.bus.now_ns-198_000_000
    expected_q,expected_v,expected_a = sampled(e.curve,.6)
    target = e.next_command((e.bus.now_ns-e.epoch)*1e-9,0)
    np.testing.assert_allclose(e.desired.positions,expected_q,rtol=0.,atol=1e-14)
    np.testing.assert_allclose(e.desired.velocities,expected_v,rtol=0.,atol=1e-14)
    np.testing.assert_allclose(e.desired.accelerations,expected_a,rtol=0.,atol=1e-14)
    np.testing.assert_allclose(e.command_velocity[:6],expected_v,rtol=0.,atol=1e-14)
    canonical,_ = original_codec(np.r_[expected_q,e.requested_targets[-2:]])
    np.testing.assert_array_equal(target[:6],canonical[:6])


def test_original_native_release_legacy_and_full_gripper_interval_keep_arm_words(tmp_path,original_codec,monkeypatch):
    from trajectory_msgs.msg import JointTrajectory
    from alicia_flexible_grasp.robot.stationary_following import SDK_QUANTUM_RAD
    c = NativeQuiesceCase(tmp_path/'native_gripper_handoff',original_codec,monkeypatch)
    outcome = 'native_handoff_incomplete'; stage = 'construct_terminal'; passed = False
    try:
        c.finish(); c.make_idle(); e = c.execution
        stage = 'release_prepare'
        states = c.lease.release_prepare()
        assert all(s.phase == c.lease.RELEASE_PENDING and s.output_gated for s in states)
        e.reference_write_barrier_candidate = True
        message = JointTrajectory(joint_names=list(ARM))
        end = point([(word-2048)*SDK_QUANTUM_RAD for word in c.lease.release_counts])
        end.time_from_start = c.bus.rospy.Duration.from_sec(.3)
        message.points = [end]; message._connection_header = {'callerid':'/motion_gateway'}
        stage = 'release_coordinate'
        e._trajectory_command(message)
        coordinate = e.curve; start = e.curve_start; retained = e.written.copy()
        assert isinstance(coordinate,GatedReferenceCoordinate)
        for age in range(0,300_000_001,2_000_000):
            stamp = start+age; c.bus.advance(stamp,run_timers=False)
            sim = (stamp-e.epoch)*1e-9; target = e.next_command(sim,e.write_step)
            np.testing.assert_array_equal(target,retained)
            e.commit_written(target,sim,e.write_step)
            # The original endpoint keeps 128 SDK/encoder samples. Publishing
            # synthetic encoder feedback at the 2ms controller check rate
            # would erase the required 300ms stationary history. Preserve the
            # original 10Hz accepted-feedback cadence; checks still run 2ms.
            if age % 100_000_000 == 0:
                c.publish_stationary_inputs(stamp)
            else:
                from control_msgs.msg import JointTrajectoryControllerState
                state = JointTrajectoryControllerState(); state.header.stamp = c.base.stamp(stamp)
                state.joint_names = list(ARM); state.desired = deepcopy(e.desired)
                measured = e.written[:6]-np.asarray(c.lease.model.bias_rad)
                state.actual = point(measured)
                state.error = point(np.asarray(e.desired.positions)-measured)
                c.controller.publish(state)
            c.deliver(); e.reference.tick()
        stage = 'release_commit_preconditions'
        from alicia_flexible_grasp.robot.endpoint_correction import sdk_counts
        ready = c.lease.query(phases=(c.lease.RELEASE_PENDING,),armed=True)
        assert all(s.stationary and s.pending_complete and s.evidence_valid
            and tuple(s.sdk_counts) == tuple(c.lease.release_counts)
            and tuple(sdk_counts(s.physical_reference_rad)) == tuple(s.sdk_counts)
            for s in ready)
        stage = 'release_commit'
        states = c.lease.release_commit()
        assert c.lease.released and all(s.phase == c.lease.LEGACY for s in states)
        assert e.reference.legacy()
        c.node._physical_reference_lease = None
        stage = 'legacy_hold'
        c.hold_until(start+1_400_000_000)
        # No controller call at this instant: the 50Hz control period's last
        # eligible sample remains at 1.400s when the 1.430s check executes.
        c.bus.advance(start+1_416_000_000,run_timers=False)
        c.publish_stationary_inputs(c.bus.now_ns); c.deliver(); e.reference.tick()
        e._joint_command(gripper_command(e,.02))
        assert e.gripper_start == start+1_418_000_000
        before_commits = len(c.writer.commits); initial_words = tuple(c.lease.release_counts)
        stage = 'independent_gripper'
        observations = []
        for stamp in range(start+1_430_000_000,start+2_250_000_001,20_000_000):
            c.bus.advance(stamp,run_timers=False); sim = (stamp-e.epoch)*1e-9
            target = e.next_command(sim,e.write_step)
            assert e.curve is coordinate and (stamp-start)*1e-9 > coordinate.duration
            np.testing.assert_array_equal(target[:6],retained[:6])
            assert not e.command_velocity[:6].any()
            e.commit_written(target,sim,e.write_step)
            c.publish_stationary_inputs(stamp); c.deliver(); e.reference.tick()
            observations.append(dict(arm_elapsed_ns=stamp-start,
                gripper_elapsed_ns=stamp-e.gripper_start,actual_written=e.written.tolist()))
        assert observations[0]['arm_elapsed_ns'] == 1_430_000_000
        assert observations[0]['gripper_elapsed_ns'] == 12_000_000
        commits = c.writer.commits[before_commits:]
        assert commits and all(tuple(row['words'][:6]) == initial_words for row in commits)
        assert any(row['words'][-1] != 1000 for row in commits)
        assert e.written[7]-e.written[6] == pytest.approx(.02)
        assert e.last_observed_step == 0 and e.status()['successful_trajectory_goals'] == 0
        outcome = 'native_release_and_full_gripper_handoff_passed'; passed = True
    finally:
        try:
            c.save(outcome,component_passed=passed,stage=stage,
                coordinate_check_step_ns=2_000_000,coordinate_encoder_period_ns=100_000_000,
                scope='constructed native protocol and original command scheduler; no mj_step or physical success',
                full_task_success=False)
        finally:
            c.close()


def test_sealed_failure_clock_arithmetic_and_previous_source_alias_are_evidence_only():
    root = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
                'simulation_supplement_completion_20261109T041430Z/gripper_clock_plan_r1247')
    plan = json.loads((root/'criteria.json').read_bytes())
    previous = plan['original_source']; raw = Path(previous['path']).read_bytes()
    assert hashlib.sha256(raw).hexdigest() == previous['sha256']
    assert (plan['actual_failure_stamp_ns']-plan['arm_coordinate_start_ns'])/1e9 == plan['arm_elapsed_sec'] == 1.43
    assert (plan['actual_failure_stamp_ns']-plan['gripper_start_ns'])/1e9 == plan['gripper_elapsed_sec'] == .012
    assert plan['gripper_elapsed_sec'] < plan['arm_coordinate_duration_sec'] < plan['arm_elapsed_sec']
    # Read-only historical source evidence, never execute an unbound old method.
    assert b'coefficients,duration=self.gripper_curve;elapsed=(stamp-self.gripper_start)/1e9' in raw
    assert b'if coordinate:self.curve.check_mapping(self,elapsed,wire)' in raw
