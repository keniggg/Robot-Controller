"""Constructed trajectory contracts; these tests never count as mj_step trials."""
import json
from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest
import rospy
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from simulation_validation.trajectory_component import (
    ARM, SourceSpline, hold_point, select_command, motion_contact_failure, checked,
    retime_with_source_controller)
from simulation_validation.evidence import reference
from alicia_flexible_grasp.robot.observation_path_guard import ObservationPathError, wire_digest


def plan():
    result=RobotTrajectory();result.joint_trajectory.joint_names=list(ARM)
    result.joint_trajectory.header.frame_id='base_link'
    for t,pos in ((0.,0.),(2.,.01)):
        p=hold_point([pos]*6);p.time_from_start=rospy.Duration.from_sec(t)
        result.joint_trajectory.points.append(p)
    return result


def test_stationary_quintic_has_known_position_and_peak_velocity():
    curve=SourceSpline(plan(),hold_point([0.]*6),dict.fromkeys(ARM,.02))
    q,v=curve.sample(.5)
    np.testing.assert_allclose(q,[.00103515625]*6,atol=1e-12)
    np.testing.assert_allclose(curve.sample(1.)[1],[.009375]*6,atol=1e-12)
    np.testing.assert_allclose(curve.sample(2.)[0],[.01]*6,atol=1e-12)
    assert not curve.sample(3.)[1].any()


def test_indexed_sampling_is_bit_exact_with_original_segment_search():
    from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
    tr=plan();tr.joint_trajectory.points=[]
    for i in range(201):
        p=hold_point([i*.00001]*6);p.time_from_start=rospy.Duration.from_sec(i*.1)
        tr.joint_trajectory.points.append(p)
    curve=SourceSpline(tr,hold_point([0.]*6),dict.fromkeys(ARM,.02))
    rng=np.random.default_rng(20261106)
    for t in [0.,.1,.2,19.9,*rng.uniform(0.,20.,200)]:
        lo,hi,c=next(row for row in curve.segments if t<row[1]);s=(t-lo)/(hi-lo)
        expected=(_polynomial(c,s),_polynomial(c[:,1:]*np.arange(1,6),s)/(hi-lo))
        actual=curve.sample(t)
        assert all(np.array_equal(a,b) for a,b in zip(actual,expected))


def test_source_timing_respects_slow_joint_and_preserves_input_geometry():
    tr=plan();tr.joint_trajectory.points[-1].positions=[0.,0.,0.,0.,0.,.1]
    original=wire_digest(tr)
    params={'/robot/strict_execution_max_joint_velocity_rad_s':.08,
            '/robot/strict_execution_joint_velocity_limits_rad_s/Joint6':.02}
    timed,audit,limits=retime_with_source_controller(tr,hold_point([0.]*6),params)
    assert wire_digest(tr)==original
    assert limits['Joint6']==.02 and limits['Joint1']==.08
    assert timed.joint_trajectory.points[-1].time_from_start.to_sec()>=9.375
    assert audit['limiting_joint']=='Joint6'
    for a,b in zip(tr.joint_trajectory.points,timed.joint_trajectory.points):assert a.positions==b.positions


def test_source_stopping_contract_detects_acceleration_when_speed_already_passes():
    tr=plan();tr.joint_trajectory.points[-1].positions=[.0001]*6
    tr.joint_trajectory.points[-1].time_from_start=rospy.Duration.from_sec(.01)
    params={'/robot/strict_execution_max_joint_velocity_rad_s':.08}
    timed,audit,_=retime_with_source_controller(tr,hold_point([0.]*6),params)
    assert timed.joint_trajectory.points[-1].time_from_start.to_sec()>.04
    assert max(audit['stopping_contract_derivatives']['maximum_acceleration_rad_s2'])<=.30


def test_source_timing_rejects_invalid_per_joint_limit():
    params={'/robot/strict_execution_max_joint_velocity_rad_s':.08,
            '/robot/strict_execution_joint_velocity_limits_rad_s/Joint6':0.}
    with pytest.raises(ValueError):retime_with_source_controller(plan(),hold_point([0.]*6),params)


def test_noetic_bridge_uses_controller_hold_and_drops_time_zero_waypoint():
    tr=plan();tr.joint_trajectory.points[0].positions=[.7]*6
    curve=SourceSpline(tr,hold_point([0.]*6),dict.fromkeys(ARM,.02))
    assert not curve.sample(0.)[0].any()
    np.testing.assert_allclose(curve.sample(1.)[0],[.005]*6,atol=1e-12)


def test_continuous_speed_guard_rejects_hidden_between_waypoint_peak():
    # Endpoint velocities are both zero, but the interpolated peak is 0.009375.
    with pytest.raises(ObservationPathError):
        SourceSpline(plan(),hold_point([0.]*6),dict.fromkeys(ARM,.009))


def test_absolute_start_requires_exact_original_integer_binding_without_rewriting_wire():
    tr=plan();stamp=1793941632189734544
    tr.joint_trajectory.header.stamp=rospy.Time(stamp//10**9,stamp%10**9)
    before=wire_digest(tr)
    with pytest.raises(ObservationPathError,match='nonzero trajectory start'):
        SourceSpline(tr,hold_point([0.]*6),dict.fromkeys(ARM,.02))
    with pytest.raises(ObservationPathError,match='binding changed'):
        SourceSpline(tr,hold_point([0.]*6),dict.fromkeys(ARM,.02),scheduled_start_ns=stamp+1)
    curve=SourceSpline(tr,hold_point([0.]*6),dict.fromkeys(ARM,.02),scheduled_start_ns=stamp)
    assert wire_digest(tr)==before
    np.testing.assert_allclose(curve.sample(1.)[0],[.005]*6,atol=1e-12)


@pytest.mark.parametrize('time',[-1.,float('nan'),float('inf')])
def test_invalid_sampling_time_never_produces_control(time):
    curve=SourceSpline(plan(),hold_point([0.]*6),dict.fromkeys(ARM,.02))
    with pytest.raises(ValueError):curve.sample(time)


def test_selected_command_follows_successful_wire_identity_not_log_order(tmp_path):
    selected=plan();other=deepcopy(selected);other.joint_trajectory.points[-1].positions=[.02]*6
    def row(tr,seq):
        return dict(sequence=seq,result=dict(joint_names=list(ARM),points=[dict(positions=list(p.positions),
            velocities=list(p.velocities),accelerations=list(p.accelerations),time_from_start_sec=p.time_from_start.to_sec())
            for p in tr.joint_trajectory.points]))
    path=tmp_path/'queries.jsonl'
    path.write_text('\n'.join(json.dumps(row(tr,seq)) for tr,seq in ((other,900),(selected,7))))
    response=SimpleNamespace(success=True,evidence_json=json.dumps(dict(success=True,execution_authorized=False,
        held_pregrasp_selection=dict(full_path=dict(command=dict(trajectory_sha256=wire_digest(selected)))))))
    reconstructed,_,sequences=select_command(path,response)
    assert wire_digest(reconstructed)==wire_digest(selected) and sequences==[7]
    response.success=False
    with pytest.raises(ValueError,match='successful read-only'):select_command(path,response)


def test_changed_input_is_rejected(tmp_path):
    path=tmp_path/'evidence';path.write_bytes(b'original');item=reference(path)
    assert checked(item)==path
    path.write_bytes(b'changed')
    with pytest.raises(ValueError,match='identity changed'):checked(item)


@pytest.mark.parametrize('body1,body2',[('Link7','diagnostic_target'),('Link6','detected_support'),('Link3','Link5')])
def test_robot_target_support_or_self_contact_stops_pregrasp(body1,body2):
    support=dict(body1='diagnostic_target',body2='detected_support',target_support=True)
    assert motion_contact_failure([support]) is None
    contact=dict(body1=body1,body2=body2,target_support=False)
    assert motion_contact_failure([support,contact])=='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT'
