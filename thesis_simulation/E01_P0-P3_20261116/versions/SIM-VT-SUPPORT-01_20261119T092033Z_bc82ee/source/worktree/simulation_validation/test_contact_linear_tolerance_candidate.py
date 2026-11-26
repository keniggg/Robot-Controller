"""Synthetic message/geometry fixtures; no actual trajectory or task acceptance."""
from copy import deepcopy
import io
import json
import math
from types import SimpleNamespace as NS

import pytest

from . import contact_linear_tolerance_candidate as candidate


def message_bytes(value):
    stream = io.BytesIO()
    value.serialize(stream)
    return stream.getvalue()


def synthetic_contact_case(constraints=None, positions=None, domain='physical'):
    """Actual ROS messages with explicitly synthetic proof-shaped records."""
    import rospy
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest

    plan = RobotTrajectory()
    names = ['Joint%d' % i for i in range(1, 7)]
    plan.joint_trajectory.joint_names = names
    plan.joint_trajectory.header.seq = 7
    plan.joint_trajectory.header.stamp = rospy.Time(11, 123)
    plan.joint_trajectory.header.frame_id = 'base_link'
    positions = list(positions if positions is not None else [-.4, -.49, .5, -.1, .2, -.6])
    for index in range(2):
        plan.joint_trajectory.points.append(JointTrajectoryPoint(
            positions=[v + .001*index for v in positions], velocities=[0.]*6,
            accelerations=[0.]*6, effort=[], time_from_start=rospy.Duration(index*2, 0)))
    reference = NS(positions=tuple(positions), velocities=(0.,)*6, accelerations=(0.,)*6)
    cfg = deepcopy(constraints) if constraints is not None else {
        **{n: dict(trajectory=.12, goal=.035) for n in names},
        'goal_time': 8., 'stopped_velocity_tolerance': .03}
    geometry = dict(trajectory_sha256=wire_digest(plan),
        scope='continuous_commanded_Link6_Link7_Link8_only',
        bridge='stationary_desired_to_first_positive_time_waypoint',
        bridge_start_joint_positions_rad=list(reference.positions), following_support=None,
        plan_id='explicit-synthetic-contact-serializer', model_sha256='a'*64, scene_sha256='b'*64,
        opening_width_m=.04, certified_minimum_clearance_m=.004,
        target_cad_projection=dict(target_envelope_unchanged=True, support_and_palm_checks_unchanged=True))
    audit = original.build_contact_linear_audit(plan, geometry, reference=reference,
        constraints=cfg, stop_duration=.5, collision_state_checks=2,
        gripper_geometry_snapshot={'synthetic_fixture': True}, reference_domain=domain)
    return NS(plan=plan, audit=audit, constraints=cfg, reference=reference, stop=.5)


def call(function, case):
    return function(case.plan, case.audit, case.constraints, case.stop, reference=case.reference)


@pytest.mark.parametrize('domain', ['physical', 'wire'])
@pytest.mark.parametrize('caps', [
    [.12]*6, [.09]*6, [.035]*6,
    [.001, .035, .06, .09, .12, .2],
    [.2, .05, .001, .08, .09, .12],
])
def test_original_producer_and_derivative_preserve_raw_inputs_and_all_nonpath_bytes(domain, caps):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    c = synthetic_contact_case(domain=domain)
    for name, cap in zip(c.plan.joint_trajectory.joint_names, caps):
        c.constraints[name]['trajectory'] = cap
    c.audit['controller_constraints_snapshot'] = deepcopy(c.constraints)
    before = (message_bytes(c.plan), deepcopy(c.audit), deepcopy(c.constraints))
    ordinary = call(original.bound_contact_linear_action_goal, c)
    records = []
    derived = call(candidate.derive(original.bound_contact_linear_action_goal, audit=records.append), c)
    assert [t.position for t in ordinary.path_tolerance] == caps
    assert [t.position for t in derived.path_tolerance] == [min(v, .09) for v in caps]
    restored = deepcopy(derived)
    for tolerance, cap in zip(restored.path_tolerance, caps):
        tolerance.position = cap
    assert message_bytes(restored) == message_bytes(ordinary)
    assert (message_bytes(c.plan), c.audit, c.constraints) == before
    assert records[0]['selected_path_position_tolerance_rad'] == [min(v, .09) for v in caps]
    assert records[0]['configured_path_position_tolerance_rad'] == caps
    assert records[0]['original_audit_modified'] is False


@pytest.mark.parametrize('bad', [None, True, False, '0.12', 0., -.1, math.nan, math.inf, -math.inf])
def test_original_invalid_paths_remain_rejected_before_intersection(bad):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    c = synthetic_contact_case()
    c.constraints['Joint3']['trajectory'] = bad
    c.audit['controller_constraints_snapshot'] = deepcopy(c.constraints)
    for function in (original.bound_contact_linear_action_goal, candidate.derive(original.bound_contact_linear_action_goal)):
        with pytest.raises(ValueError):
            call(function, c)


@pytest.mark.parametrize('fault', ['geometry_digest', 'clearance', 'bridge', 'target', 'reference',
    'nonstationary', 'raw_snapshot', 'stop', 'goal', 'velocity', 'grace', 'opening', 'missing_path'])
def test_original_geometry_and_nonpath_rejections_remain(fault):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    c = synthetic_contact_case()
    if fault == 'geometry_digest': c.audit['commanded_geometry']['trajectory_sha256'] = 'c'*64
    elif fault == 'clearance': c.audit['commanded_geometry']['certified_minimum_clearance_m'] = .002999
    elif fault == 'bridge': c.audit['commanded_geometry']['bridge'] = 'other'
    elif fault == 'target': c.audit['commanded_geometry']['target_cad_projection']['target_envelope_unchanged'] = False
    elif fault == 'reference': c.reference.positions = tuple(v+1e-9 for v in c.reference.positions)
    elif fault == 'nonstationary': c.reference.velocities = (0., 0., 0., .001, 0., 0.)
    elif fault == 'raw_snapshot': c.constraints['Joint1']['trajectory'] = .08
    elif fault == 'stop': c.stop = .4
    elif fault == 'opening': c.audit['opening_width_m'] = .06
    else:
        if fault == 'goal': c.constraints['Joint1']['goal'] = 0.
        elif fault == 'velocity': c.constraints['stopped_velocity_tolerance'] = -.01
        elif fault == 'grace': c.constraints['goal_time'] = 0.
        else: del c.constraints['Joint1']['trajectory']
        c.audit['controller_constraints_snapshot'] = deepcopy(c.constraints)
    for function in (original.bound_contact_linear_action_goal, candidate.derive(original.bound_contact_linear_action_goal)):
        with pytest.raises(ValueError):
            call(function, c)


@pytest.mark.parametrize('kwargs', [dict(enabled=1), dict(enabled=True),
    dict(enabled=True, qualified_phase=True, virtual_execution=True, task_clock='wall'),
    dict(enabled=True, qualified_phase=1, virtual_execution=True, task_clock='physics'),
    dict(enabled=True, qualified_phase=True, virtual_execution=1, task_clock='physics')])
def test_install_rejects_invalid_scope_before_output_access(tmp_path, kwargs):
    with pytest.raises(ValueError): candidate.install(tmp_path/'candidate', **kwargs)
    assert not (tmp_path/'candidate').exists()


def test_default_off_does_not_import_or_replace_producer_or_create_output(tmp_path):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    before = original.bound_contact_linear_action_goal
    candidate.install(tmp_path/'candidate')()
    assert original.bound_contact_linear_action_goal is before
    assert not (tmp_path/'candidate').exists()


def test_source_native_and_observation_hashes_are_required(monkeypatch):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    for path in candidate.EXPECTED_SOURCES:
        with monkeypatch.context() as patch:
            patch.setattr(candidate, 'EXPECTED_SOURCES', {**candidate.EXPECTED_SOURCES, path: '0'*64})
            with pytest.raises(ValueError, match='source changed'):
                candidate.derive(original.bound_contact_linear_action_goal)


def test_installed_builder_records_limits_and_restores_original(monkeypatch, tmp_path):
    from alicia_flexible_grasp.robot import contact_linear_reference as original
    monkeypatch.setattr(candidate, 'bound_output', lambda: tmp_path)
    ordinary = original.bound_contact_linear_action_goal
    output = tmp_path/'candidate'
    restore = candidate.install(output, enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics')
    try:
        c = synthetic_contact_case()
        assert [t.position for t in call(original.bound_contact_linear_action_goal, c).path_tolerance] == [.09]*6
        assert c.audit['controller_constraints_snapshot']['Joint1']['trajectory'] == .12
        rows = [json.loads(p.read_text()) for p in sorted(output.glob('[0-9]*.json'))]
        assert rows and all(r['configured_path_position_tolerance_rad'] == [.12]*6 for r in rows)
        assert all(r['selected_path_position_tolerance_rad'] == [.09]*6 for r in rows)
        cfg = json.loads((output/'configuration.json').read_text())
        assert cfg['proof']['all_other_ast_unchanged'] and cfg['native_receiver_modified'] is False
        with pytest.raises(ValueError, match='original'):
            candidate.install(tmp_path/'duplicate', enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics')
    finally:
        restore()
    assert original.bound_contact_linear_action_goal is ordinary
    assert [t.position for t in call(ordinary, synthetic_contact_case()).path_tolerance] == [.12]*6
