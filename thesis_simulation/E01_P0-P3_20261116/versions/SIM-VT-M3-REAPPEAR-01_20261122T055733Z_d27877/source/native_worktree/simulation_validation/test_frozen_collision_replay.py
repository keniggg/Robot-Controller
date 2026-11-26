"""Receipt/wire/boundary contracts; these tests do not claim physical success."""
from copy import deepcopy
import gzip
import hashlib
import json
from pathlib import Path

import pytest

from simulation_validation import frozen_collision_replay as replay


def test_compressed_and_uncompressed_bytes_are_independently_bound(tmp_path):
    raw = b'{"diagnostic_only":true,"execution_authorized":false}'
    encoded = gzip.compress(raw, mtime=0)
    path = tmp_path/(hashlib.sha256(raw).hexdigest()+'.json.gz')
    path.write_bytes(encoded)
    value, ref = replay.read_receipt(path)
    assert value['execution_authorized'] is False
    assert ref['sha256'] == hashlib.sha256(encoded).hexdigest()
    assert ref['object_sha256'] == hashlib.sha256(raw).hexdigest()
    path.write_bytes(gzip.compress(raw+b' ', mtime=0))
    with pytest.raises(ValueError, match='content address'):
        replay.read_receipt(path)


def test_receipt_symlink_cannot_substitute_a_different_input(tmp_path):
    raw = b'{}'
    path = tmp_path/(hashlib.sha256(raw).hexdigest()+'.json.gz')
    path.write_bytes(gzip.compress(raw, mtime=0))
    alias = tmp_path/'alias.json.gz'
    alias.symlink_to(path)
    with pytest.raises(ValueError, match='canonical'):
        replay.read_receipt(alias)


def _curve_data():
    import rospy
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from alicia_flexible_grasp.robot.contact_replay_receipt import trajectory_data

    curve = RobotTrajectory()
    tr = curve.joint_trajectory
    tr.header.seq = 17
    tr.header.frame_id = 'base_link'
    tr.header.stamp = rospy.Time(1793939855, 398847674)
    tr.joint_names = ['Joint%d' % n for n in range(1, 7)]
    tr.points = [
        JointTrajectoryPoint(positions=[.1*n for n in range(6)],
            velocities=[], accelerations=[], effort=[], time_from_start=rospy.Duration(0, 0)),
        JointTrajectoryPoint(positions=[.2*n for n in range(6)],
            velocities=[-.001*n for n in range(6)], accelerations=[.002*n for n in range(6)],
            effort=[float(n) for n in range(6)], time_from_start=rospy.Duration(3, 139855659)),
    ]
    return trajectory_data(curve)


def test_wire_restore_preserves_nanoseconds_headers_and_empty_derivatives():
    from alicia_flexible_grasp.robot.contact_replay_receipt import trajectory_data
    data = _curve_data()
    before = deepcopy(data)
    restored = replay.restore_curve(data)
    assert trajectory_data(restored) == data == before
    assert restored.joint_trajectory.header.stamp.to_nsec() == 1793939855398847674
    assert restored.joint_trajectory.points[0].velocities == []
    assert restored.joint_trajectory.points[1].time_from_start.to_nsec() == 3139855659


@pytest.mark.parametrize('field', ('header', 'time', 'position', 'derivative'))
def test_one_changed_wire_field_is_not_an_exact_replay(field):
    data = _curve_data()
    if field == 'header':
        data['header']['stamp_ns'] += 1
    elif field == 'time':
        data['points'][1]['time_from_start_ns'] += 1
    elif field == 'position':
        data['points'][1]['positions'][2] += 1e-9
    else:
        data['points'][0]['velocities'] = [0.]*6
    with pytest.raises(ValueError, match='original wire'):
        replay.restore_curve(data)


def test_hold_restoration_keeps_recorded_nonzero_derivatives_for_original_gate():
    # The replay must not manufacture a stationary hold to get past the gate.
    from alicia_flexible_grasp.robot.contact_replay_receipt import controller_hold_data
    data = dict(positions=[.1]*6, velocities=[.2]*6, accelerations=[.3]*6,
                effort=[.4]*6, time_from_start_ns=1793939855398847674)
    assert controller_hold_data(replay.restore_point(data)) == data


def test_source_change_is_rejected_before_any_geometry_call(tmp_path, monkeypatch):
    source = tmp_path/'guard.py'
    source.write_text('original')
    monkeypatch.setattr(replay, 'SOURCE_PATHS', {'guard.py': source})
    receipt = dict(config=dict(replay_source_sha256={
        'guard.py': hashlib.sha256(b'original').hexdigest()}), first_failed_sample={})
    replay.verify_sources(receipt)
    source.write_text('changed')
    with pytest.raises(ValueError, match='source changed'):
        replay.verify_sources(receipt)


def test_missing_source_binding_is_not_silently_filled_from_current_code():
    with pytest.raises(ValueError, match='complete original'):
        replay.verify_sources(dict(config=dict(replay_source_sha256={}), first_failed_sample={}))


def test_terminal_success_never_becomes_a_path_certificate():
    terminal = replay.outcome(lambda: dict(checked=True, path_verified=False), False, ValueError)
    assert terminal['accepted'] is True
    assert terminal['path_verified'] is False


def test_rejection_keeps_the_original_sample_and_no_path_certificate():
    sample = dict(label='13-end', endpoint_screen_only=True,
                  continuous_validation_executed=False)
    def reject():
        error = ValueError('target OBB collision at 13-end/right_finger')
        error.contact_replay_sample = sample
        raise error
    result = replay.outcome(reject, True, ValueError)
    assert result['accepted'] is False and result['path_verified'] is False
    assert result['sample'] == sample


def test_recorded_projection_does_not_claim_penetration_or_zero_bias():
    receipt = dict(first_failed_sample=dict(cad_target_projection=dict(
        axis_base=[0., 1., 0.], target_projection_m=[-.019, .0246],
        finger_projection_m=[.02405, .079])), following_sample=dict(
        sdk_positions_rad=[.003]*6, accepted_positions_rad=[.001]*6))
    result = replay.measured_projection(receipt)
    assert result['signed_interval_gap_m'] == pytest.approx(-.00055)
    assert result['recorded_sdk_minus_encoder_rad'] == [.002]*6
    assert result['gap_is_not_penetration_depth'] is True
    assert result['physical_collision_proven'] is False
    assert result['zero_bias_counterfactual'] is False


def test_default_cli_is_read_only_and_does_not_execute_geometry(tmp_path, monkeypatch, capsys):
    raw = b'{}'
    path = tmp_path/'sha256'/'ab'/(hashlib.sha256(raw).hexdigest()+'.json.gz')
    path.parent.mkdir(parents=True)
    path.write_bytes(gzip.compress(raw, mtime=0))
    before = {str(p) for p in tmp_path.rglob('*')}
    def forbidden(*args):
        raise AssertionError('default CLI must not run geometry')
    monkeypatch.setattr(replay, 'replay_case', forbidden)
    assert replay.main(['--receipt-root', str(tmp_path)]) == 0
    assert {str(p) for p in tmp_path.rglob('*')} == before
    assert json.loads(capsys.readouterr().out)['hardware_access'] is False


def test_execute_requires_kernel_isolation_before_algorithm_imports(monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX', raising=False)
    with pytest.raises(RuntimeError, match='private kernel isolation'):
        replay.bound_output()
