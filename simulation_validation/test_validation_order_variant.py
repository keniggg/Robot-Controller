"""MOCK ordering/ownership tests and a real saved interior-collision replay.

Mock planning results are not physics or task acceptance. All execution is
scheduled by the parent in the kernel-isolated test environment.
"""
from copy import deepcopy
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
import pytest

from simulation_validation import validation_order_variant as variant


TESTS = variant.WORKSPACE/'src/alicia_flexible_grasp_supervisor/tests'
INTERIOR_RECEIPT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
    'simulation_full_task_integration_20261106T044746Z/virtual_execution_initial_variant_r41/'
    'physics/production_graph/planning_diagnostics/contact_replay_receipts/sha256/54/'
    '54847af2df08791978c75f65917a3e97286fa3ca57c115974f167e4f8adf150f.json.gz')


def fixture(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(TESTS))
    from test_contact_sequence_precheck import gateway_case, module
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    node, planner, request, params, sample = gateway_case(monkeypatch)
    params['/grasp'].update(unknown_approach_held_axes_feedforward_enabled=True,
        pregrasp_cartesian_compensation_enabled=True, unknown_pregrasp_feedforward_enabled=True,
        unknown_pregrasp_held_axes_feedforward_enabled=True)
    constructors, validations, inputs = [], [], []
    bias = np.asarray(sample['sdk_positions_rad'])-sample['accepted_positions_rad']
    selected = np.asarray(sample['sdk_positions_rad'])+np.array([.02, 0., 0., 0., 0., 0.])
    pre = selected+np.array([.001, 0., 0., 0., 0., 0.])
    end = pre+np.array([0., 0., .002, 0., 0., 0.])

    def prediction():
        return dict(success=True, nominal_pregrasp_command_rad=selected.tolist(),
            sdk_minus_encoder_rad=bias.tolist(),
            predicted_pregrasp=dict(steps_predicted=1, predicted_command_positions_rad=pre.tolist(),
                predicted_positions_rad=(pre-bias).tolist()),
            predicted_approach=dict(steps_predicted=1, predicted_command_positions_rad=end.tolist(),
                predicted_positions_rad=(end-bias).tolist()))

    def curve(state, goal):
        result = RobotTrajectory()
        result.joint_trajectory.header.seq = 37
        result.joint_trajectory.header.frame_id = 'base_link'
        result.joint_trajectory.header.stamp = module.rospy.Time(17, 123456789)
        result.joint_trajectory.joint_names = list(module.ARM_NAMES)
        values = dict(zip(state.joint_state.name, state.joint_state.position))
        initial = [values[n] for n in module.ARM_NAMES]
        result.joint_trajectory.points = [JointTrajectoryPoint(positions=list(q),
            velocities=[0.]*6, accelerations=[0.]*6, effort=[.01]*6,
            time_from_start=module.rospy.Duration(i, 111111111 if i else 0))
            for i, q in enumerate((initial, goal))]
        return result

    def planned(kind, state, goal):
        result = curve(state, goal)
        constructors.append((kind, module.wire_digest(state), module.wire_digest(result)))
        return result, 'explicit MOCK path'
    planner._plan_pose_from_start_state = lambda state, pose, **kw: planned('pose', state, selected)
    planner._plan_joint_from_start_state = lambda state, q, **kw: planned('joint', state, q)
    planner._plan_cartesian_from_start_state = lambda state, target: planned('cartesian', state, selected)
    monkeypatch.setattr(module, 'select_held_pregrasp_endpoint', lambda *a, **kw: (selected.tolist(), prediction()))
    monkeypatch.setattr(module, 'predict_held_approach', lambda *a: a[-1].update(prediction()))

    def selected_check(*args, **kwargs):
        args[9]()  # same live absolute-deadline callback as the original checker
        stage = kwargs.get('replay_stage', 'pregrasp')
        validations.append(stage)
        inputs.append((stage, module.wire_digest(args[0]), module.wire_digest(args[7]), deepcopy(args[2])))
        bounds = kwargs.get('command_path_validator')
        if bounds is not None:
            bounds(args[0])  # real original held-cell/spline validator
        return dict(scope='constant_bias_full_pregrasp_curves', execution_authorized=False,
            future_following_verified=False, command=dict(wire=module.wire_digest(args[0])),
            predicted_actual=dict(mocked=True))
    monkeypatch.setattr(module, 'validate_selected_pregrasp_path', selected_check)

    def contact_check(*args, **kwargs):
        validations.append('contact')
        inputs.append(('contact', module.wire_digest(args[0]), module.wire_digest(args[8]), deepcopy(args[2])))
        return dict(scope='constant_current_bias_prediction', execution_authorized=False,
            future_following_verified=False, nominal_geometry=dict(mocked=True),
            predicted_command_geometry=dict(mocked=True), collision_state_checks=1)
    monkeypatch.setattr(module, 'validate_contact_prediction', contact_check)

    def sequence(targets, names, linear, **kw):
        state = deepcopy(kw['start_state_override'])
        for name, target in zip(names, targets):
            try:
                if name == 'pregrasp': path, _ = kw['pregrasp_planner'](state, target)
                elif name == 'approach': path, _ = kw['approach_planner'](state, target)
                else: path, _ = planner._plan_cartesian_from_start_state(state, target)
                kw['stage_validator'](name, state, path, target)
                next_state = deepcopy(state)
                values = dict(zip(path.joint_trajectory.joint_names, path.joint_trajectory.points[-1].positions))
                next_state.joint_state.position = [values.get(n, v) for n, v in
                    zip(next_state.joint_state.name, next_state.joint_state.position)]
                state = kw['stage_state_transform'](name, next_state)
            except Exception as exc:
                return False, str(getattr(exc, 'code', 'MOVEIT_CHECK_ERROR')), name, {}, str(exc)
        return True, '', '', dict(path_cost=.5, max_delta=.2), 'explicit MOCK sequence'
    planner.check_pose_sequence.side_effect = sequence
    monkeypatch.setattr(variant, 'bound_output', lambda: tmp_path)
    return NS(node=node, planner=planner, request=request, params=params, sample=sample,
        module=module, constructors=constructors, validations=validations, inputs=inputs,
        selected_check=selected_check, contact_check=contact_check, output=tmp_path/'order')


def test_disabled_install_is_inert(tmp_path, monkeypatch):
    monkeypatch.setattr(variant, 'bound_output', lambda: pytest.fail('disabled isolated import'))
    variant.install(tmp_path/'absent')()
    assert not (tmp_path/'absent').exists()


def test_minimal_transform_preserves_original_constructors_and_actual_starts(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    original = f.module.ContactSequencePrecheckGateway.handle_contact_sequence_precheck
    before, after, proof = variant.transformed_source(original)
    assert proof['transforms'] == 7 and proof['constructor_ast_unchanged']
    assert proof['actual_stage_state_ast_unchanged']
    assert variant._construction_ast(before) == variant._construction_ast(after)
    assert 'begin_sdk=tuple(begin_sdk), final_sdk=tuple(final_sdk)' in after
    for phrase in ('completion_sample=current', 'MoveIt scene changed while planning',
                   'following feedback changed while planning', 'wall_deadline = time.monotonic() + (deadline-now)'):
        assert before.count(phrase) == after.count(phrase) == 1


def test_survivor_same_wire_all_checks_and_both_guide_closures_are_fresh(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    baseline = f.node.handle_contact_sequence_precheck(f.request)
    assert baseline.success, baseline.message
    baseline_constructors, baseline_inputs = deepcopy(f.constructors), deepcopy(f.inputs)
    assert f.validations == ['pregrasp', 'approach', 'approach', 'contact']
    old_cache = deepcopy(f.node._contact_precheck_cache)
    f.constructors.clear(); f.validations.clear(); f.inputs.clear()
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert response.success, response.message
        assert f.constructors == baseline_constructors
        assert f.validations == ['contact', 'pregrasp', 'approach', 'approach']
        assert sorted(f.inputs, key=lambda x: (x[0], x[1])) == sorted(baseline_inputs, key=lambda x: (x[0], x[1]))
        audit = json.loads(response.evidence_json)
        assert audit['prediction_cache_hit'] is False
        assert audit['validation_order']['all_deferred_checks_completed']
        assert [x['status'] for x in audit['validation_order']['deferred_checks']] == ['original_checks_passed']*3
        assert audit['held_pregrasp_selection']['full_path']['scope'] == 'constant_bias_full_pregrasp_curves'
        assert f.node._contact_precheck_cache == old_cache
        f.constructors.clear(); f.validations.clear()
        again = f.node.handle_contact_sequence_precheck(f.request)
        assert again.success and f.constructors == baseline_constructors
        assert f.validations == ['contact', 'pregrasp', 'approach', 'approach']
        assert not hasattr(variant.LOCAL, 'request')
    finally:
        restore()


@pytest.mark.parametrize('failure_stage', ['pregrasp', 'approach'])
def test_deferred_failure_retains_original_stage_and_never_caches(monkeypatch, tmp_path, failure_stage):
    f = fixture(monkeypatch, tmp_path)
    def reject(*args, **kwargs):
        stage = kwargs.get('replay_stage', 'pregrasp')
        if stage == failure_stage:
            raise f.module.ContactPrecheckError('actual original '+stage+' collision')
        return f.selected_check(*args, **kwargs)
    monkeypatch.setattr(f.module, 'validate_selected_pregrasp_path', reject)
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert response.success is False and response.failed_stage == failure_stage
        assert 'original '+failure_stage+' collision' in response.message
        audit = json.loads(response.evidence_json)
        assert audit['validation_order']['contact_validation_completed']
        assert not audit['validation_order']['all_deferred_checks_completed']
        assert not getattr(f.node, '_contact_precheck_cache', {})
        assert audit.get('contact_terminal_failure') is None
    finally:
        restore()


def test_contact_failure_leaves_every_pending_report_explicitly_unverified(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    def reject(*args, **kwargs):
        f.validations.append('contact')
        raise f.module.ContactPrecheckError('nominal interior collision')
    monkeypatch.setattr(f.module, 'validate_contact_prediction', reject)
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert not response.success and response.failed_stage == 'grasp'
        assert f.validations == ['contact']
        audit = json.loads(response.evidence_json)
        pending = audit['held_pregrasp_selection']['full_path']
        assert pending['scope'] == 'deferred_original_validation_pending'
        assert pending['path_verified'] is False and pending['execution_authorized'] is False
        rows = json.loads((f.output/'000001.json').read_text())['deferred_checks']
        assert len(rows) == 3 and all(x['status'] == 'not_executed_request_rejected' for x in rows)
        assert not getattr(f.node, '_contact_precheck_cache', {})
    finally:
        restore()


def test_final_fresh_feedback_gate_is_still_authoritative(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    contact = f.module.validate_contact_prediction
    def changed(*args, **kwargs):
        report = contact(*args, **kwargs)
        f.sample['accepted_positions_rad'][0] += 2*f.module.Q
        return report
    monkeypatch.setattr(f.module, 'validate_contact_prediction', changed)
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert not response.success and 'following feedback changed' in response.message
        assert f.validations == ['contact', 'pregrasp', 'approach', 'approach']
        assert not getattr(f.node, '_contact_precheck_cache', {})
    finally:
        restore()


def test_deferred_checks_cannot_refresh_consumed_absolute_deadline(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    clock = [100.]
    monkeypatch.setattr(f.module.rospy, 'get_time', lambda: clock[0])
    contact = f.module.validate_contact_prediction
    def consumes_deadline(*args, **kwargs):
        report = contact(*args, **kwargs)
        clock[0] = 111.  # request deadline remains the original 110 seconds
        return report
    monkeypatch.setattr(f.module, 'validate_contact_prediction', consumes_deadline)
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert not response.success and response.failure_code == 'MOVEIT_TIMEOUT'
        assert response.failed_stage == 'pregrasp'
        assert 'deadline consumed' in response.message
        assert f.request.deadline.to_sec() == 110.
        assert not getattr(f.node, '_contact_precheck_cache', {})
    finally:
        restore()


def test_missing_original_constructor_check_cannot_return_success(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    def missing(targets, names, linear, **kw):
        state = deepcopy(kw['start_state_override'])
        path, _ = f.planner._plan_cartesian_from_start_state(state, targets[2])
        try:
            kw['stage_validator']('grasp', state, path, targets[2])
        except Exception as exc:
            return False, 'MOVEIT_CHECK_ERROR', 'grasp', {}, str(exc)
        return True, '', '', dict(path_cost=0., max_delta=0.), 'incomplete MOCK planner'
    f.planner.check_pose_sequence.side_effect = missing
    restore = variant.install(f.output, enabled=True)
    try:
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert not response.success and 'missing original pregrasp checks' in response.message
        assert not getattr(f.node, '_contact_precheck_cache', {})
    finally:
        restore()


def test_source_values_mutated_after_enqueue_do_not_change_frozen_checks(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk, FrozenObservationScene
    fk = SerialUrdfFk(f.params['/robot_description'], f.module.ARM_NAMES)
    scene = FrozenObservationScene.from_contact_plan(f.request.plan)
    gripper = f.module.contact_precheck_gripper(f.params['/grasp_6d/remote/gripper_geometry'])
    state = f.planner.robot.get_current_state()
    path, _ = f.planner._plan_joint_from_start_state(state, f.sample['sdk_positions_rad'])
    sample = deepcopy(f.sample)
    req = variant._Request(f.module, f.request)
    placeholder = req.selected(path, fk, sample, scene, gripper, .05, f.planner, state,
        f.node._contact_command_collision_check, lambda: 10.)
    bound = req.jobs[0]['row']['binding_sha256']
    path.joint_trajectory.header.stamp.nsecs += 1
    path.joint_trajectory.points[0].effort[0] += .5
    sample['sdk_positions_rad'][0] += .1
    state.joint_state.position[0] += .1
    assert req.jobs[0]['row']['binding_sha256'] == bound
    assert variant.digest(variant._fingerprint(f.module, req.jobs[0]['args'], req.jobs[0]['kwargs'])) == bound
    req.contact_complete = True
    req.drain()
    assert placeholder['scope'] == 'constant_bias_full_pregrasp_curves'


def test_other_thread_and_unsupported_configuration_use_original_functions(monkeypatch, tmp_path):
    f = fixture(monkeypatch, tmp_path)
    original_selected = f.module.validate_selected_pregrasp_path
    restore = variant.install(f.output, enabled=True)
    try:
        assert f.module.validate_selected_pregrasp_path is original_selected
        found = []
        variant.LOCAL.request = object()
        thread = threading.Thread(target=lambda: found.append(getattr(variant.LOCAL, 'request', None)))
        thread.start(); thread.join(timeout=2)
        assert not thread.is_alive() and found == [None]
        del variant.LOCAL.request
        f.params['/grasp']['unknown_pregrasp_held_axes_feedforward_enabled'] = False
        # Unsupported construction keeps the original handler; this mock
        # planner deliberately rejects its missing lookahead callbacks.
        response = f.node.handle_contact_sequence_precheck(f.request)
        assert not response.success
        assert 'validation_order' not in json.loads(response.evidence_json)
        assert not list(f.output.glob('[0-9]*.json'))
    finally:
        if hasattr(variant.LOCAL, 'request'): del variant.LOCAL.request
        restore()


def test_real_r41_terminal_survivor_is_rejected_by_unchanged_interior_validator(monkeypatch):
    if not INTERIOR_RECEIPT.exists():
        pytest.skip('sealed r41 same-wire interior counterexample unavailable')
    from simulation_validation import frozen_collision_replay as replay
    from alicia_flexible_grasp.robot import contact_sequence_precheck as module
    from alicia_flexible_grasp.robot.observation_path_guard import FrozenObservationScene, SerialUrdfFk
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import RobotState
    receipt, _ = replay.read_receipt(INTERIOR_RECEIPT)
    replay.verify_sources(receipt)
    path = replay.restore_curve(receipt['checked_curve'])
    fk = SerialUrdfFk(receipt['model']['xml'], path.joint_trajectory.joint_names)
    scene = FrozenObservationScene(**{key: np.asarray(value) if key in ('normal', 'center', 'rotation', 'size') else value
        for key, value in receipt['scene'].items()})
    gripper = GripperGeometry(**receipt['config']['evaluated_gripper'])
    goal = Pose()
    values = receipt['plan_data']['poses_xyz_xyzw'][2]
    for key, value in zip('xyz', values[:3]): setattr(goal.position, key, value)
    for key, value in zip('xyzw', values[3:]): setattr(goal.orientation, key, value)
    sample = receipt['following_sample']
    shifted, _ = module.predict_contact_command_path(path, fk, sample, goal)
    for curve in (path, shifted):
        assert module.contact_curve_terminal_collision(curve, fk, scene, gripper, receipt['opening_m'])
    collision = mock.Mock(return_value=1)
    planner = NS(_retime_cartesian_plan=deepcopy,
        _same_joint_path_geometry=lambda a, b: module.wire_digest(a) == module.wire_digest(b))
    before = module.wire_digest(path)
    with pytest.raises(module.ContactPrecheckError, match='nominal continuous geometry:.*7-end/left_finger'):
        module.validate_contact_prediction(path, fk, sample, goal, scene, gripper, receipt['opening_m'],
            planner, RobotState(), collision, lambda: 10.)
    assert module.wire_digest(path) == before
    collision.assert_not_called()
