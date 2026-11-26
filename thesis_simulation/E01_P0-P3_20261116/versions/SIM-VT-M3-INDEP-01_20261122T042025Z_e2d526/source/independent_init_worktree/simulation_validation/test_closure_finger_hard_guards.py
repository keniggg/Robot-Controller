"""Constructed guard execution using actual worker AST, never physical evidence.

Additional draft, excluded from candidate.patch. Not executed by its author.
"""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import ast
import numpy as np
import pytest

from simulation_validation.closure_finger_tracking import Tracking
from simulation_validation.closure_world_evidence import ClosureWorldChecks

WORKER = Path(__file__).with_name('a_physics_worker.py')


def constants(node):
    return {x.value for x in ast.walk(node)
        if isinstance(x, ast.Constant) and isinstance(x.value, str)}


def actual_guard_block():
    """Extract the original assignment and 3 original guard statements."""
    tree = ast.parse(WORKER.read_bytes())
    matches = []
    for loop in ast.walk(tree):
        if not isinstance(loop, ast.While):
            continue
        for index, node in enumerate(loop.body):
            if (isinstance(node, ast.If) and isinstance(node.test, ast.Name)
                    and node.test.id == 'warnings'
                    and 'FINGER_TRACKING_ERROR' in constants(node)):
                matches.append((loop, index))
    assert len(matches) == 1, 'original worker failure owner changed: review extraction'
    loop, index = matches[0]
    nodes = loop.body[index - 1:index + 3]
    assert len(nodes) == 4 and isinstance(nodes[0], ast.Assign)
    assert ast.dump(nodes[0].targets[0]) == ast.dump(ast.Name(id='failure', ctx=ast.Store()))
    assert isinstance(nodes[2], ast.If) and isinstance(nodes[3], ast.If)
    assert 'stage_contact_failure' in {x.id for x in ast.walk(nodes[2]) if isinstance(x, ast.Name)}
    assert 'closure_checks' in {x.id for x in ast.walk(nodes[3]) if isinstance(x, ast.Name)}
    return ast.fix_missing_locations(ast.Module(body=deepcopy(nodes), type_ignores=[]))


def run_actual_guards(env):
    # No import/initialization/main entry of a_physics_worker is executed.
    exec(compile(actual_guard_block(), str(WORKER), 'exec'), env)
    return env['failure']


def environment(*, policy='dynamic', phase='COMPLIANT_CLOSE', error=.001060318):
    original_mocap_pos = np.zeros((1, 3))
    original_mocap_quat = np.array([[1., 0., 0., 0.]])
    data = NS(time=.002, actuator_force=np.zeros(8),
        mocap_pos=original_mocap_pos.copy(), mocap_quat=original_mocap_quat.copy(),
        xfrc_applied=np.zeros((3, 6)), qfrc_applied=np.zeros(8),
        xmat=np.eye(3).reshape(1, 9))
    model = NS(jnt_range=np.tile([-1., 1.], (8, 1)),
        actuator_forcerange=np.tile([-5., 5.], (8, 1)))
    tracker = None
    if policy == 'dynamic':
        tracker = Tracking(timestep_sec=.002)
        tracker.observe(step=1, simulation_time_sec=.002, phase=phase, error_m=error)
    elif policy != 'strict':
        raise ValueError('constructed test policy unknown')
    return dict(np=np, args=NS(qualify_stability=True), warnings=[], before=0.,
        cost=100_000, gap=.04, q=np.zeros(8), model=model, data=data,
        c={'joints': np.arange(8)}, mocap_pos=original_mocap_pos,
        mocap_quat=original_mocap_quat, arm_speed=0., arm_error=0.,
        finger_error=error, mimic_residual=0., finger_tracking=tracker,
        config={'engineering_stability_criteria': dict(max_arm_speed_rad_s=1.,
            max_arm_error_rad=.05, max_finger_error_m=.001,
            max_mimic_residual_m=.0005)}, component=None, closure_checks=None,
        last_measurement=None, current={'phase': phase}, graph=NS(phase=lambda: phase), palm=0)


def test_actual_default_strict_stops_and_dynamic_only_defers_same_finger_error():
    strict = environment(policy='strict')
    dynamic = environment()
    assert run_actual_guards(strict) == 'FINGER_TRACKING_ERROR'
    assert run_actual_guards(dynamic) is None
    assert not dynamic['finger_tracking'].strict_passed
    assert dynamic['finger_tracking'].first_crossing['error_m'] == strict['finger_error']


@pytest.mark.parametrize('kind,expected', [
    ('numeric', 'MUJOCO_NUMERICAL_INSTABILITY'),
    ('clock_reset', 'SIMULATION_CLOCK_RESET'), ('step_watchdog', 'STEP_WATCHDOG'),
    ('aperture', 'PHYSICAL_APERTURE_LIMIT'), ('joint_range', 'PHYSICAL_JOINT_LIMIT'),
    ('actuator_force', 'ACTUATOR_FORCE_LIMIT'),
    ('support_position', 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'),
    ('support_orientation', 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'),
    ('external_cartesian_force', 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'),
    ('external_joint_force', 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'),
    ('arm_speed', 'ARM_SPEED_DIVERGENCE'), ('arm_error', 'ARM_TRACKING_ERROR'),
    ('mimic', 'FINGER_MIMIC_RESIDUAL'),
])
def test_actual_other_hard_guards_still_stop_while_dynamic_finger_exceeds(kind, expected):
    e = environment()
    if kind == 'numeric': e['warnings'] = ['constructed BADQPOS warning']
    elif kind == 'clock_reset': e['data'].time = e['before']
    elif kind == 'step_watchdog': e['cost'] = 2_000_000_001
    elif kind == 'aperture': e['gap'] = .050001
    elif kind == 'joint_range': e['q'][0] = 1.01
    elif kind == 'actuator_force': e['data'].actuator_force[6] = 5.01
    elif kind == 'support_position': e['data'].mocap_pos[0, 0] = .001
    elif kind == 'support_orientation': e['data'].mocap_quat[0, 1] = .001
    elif kind == 'external_cartesian_force': e['data'].xfrc_applied[0, 0] = .001
    elif kind == 'external_joint_force': e['data'].qfrc_applied[0] = .001
    elif kind == 'arm_speed': e['arm_speed'] = 1.01
    elif kind == 'arm_error': e['arm_error'] = .05001
    elif kind == 'mimic': e['mimic_residual'] = .00050001
    else: raise AssertionError(kind)
    assert run_actual_guards(e) == expected
    assert e['finger_error'] > .001 and not e['finger_tracking'].strict_passed


@pytest.mark.parametrize('phase', ['gravity_hold', 'MOVE_PREGRASP', 'APPROACH_TARGET', 'LIFT_OBJECT'])
def test_actual_nonclosing_phases_retain_finger_hard_stop(phase):
    assert run_actual_guards(environment(phase=phase)) == 'FINGER_TRACKING_ERROR'


@pytest.fixture
def actual_world_checks():
    from simulation_validation.a_twin_evaluator import load_engine
    _, actual_np, engine = load_engine()
    return ClosureWorldChecks(engine, actual_np)


def pair(body1='diagnostic_target', body2='Link7', distance=-.0001):
    return dict(body1=body1, body2=body2, distance_m=distance,
        position_m=[0., -.01, 0.], normal_contact_frame=[0., 1., 0.], normal_force_n=.2)


def world_input(pairs, position=None):
    return dict(target_position_m=[0., 0., 0.] if position is None else position,
        aperture_m=.03, contact_pairs=pairs)


@pytest.mark.parametrize('pairs', [
    [pair(body2='Link6')],  # actual classifier: palm-object
    [pair('detected_support', 'Link7')],  # actual classifier: robot-support
    [pair('diagnostic_target', 'detected_support', -.00401)],
    [pair('Link2', 'Link4')],  # actual world observer: robot self contact
])
def test_actual_collision_observer_still_stops_after_finger_deferred(actual_world_checks, pairs):
    e = environment()
    e.update(closure_checks=actual_world_checks, last_measurement=world_input(pairs))
    assert run_actual_guards(e) == 'MUJOCO_COLLISION'
    assert actual_world_checks.samples == 1
    assert actual_world_checks.closing_samples == 0  # collision rejected before phase accounting


def test_actual_early_contact_remains_hard_outside_closing(actual_world_checks):
    e = environment(phase='APPROACH_TARGET', error=0.)
    e.update(closure_checks=actual_world_checks, last_measurement=world_input([pair()]))
    assert run_actual_guards(e) == 'MUJOCO_CONTACT_BEFORE_CLOSING'
    assert actual_world_checks.closing_samples == 0


def test_actual_lift_is_still_forbidden(actual_world_checks):
    e = environment(phase='LIFT_OBJECT', error=0.)
    e.update(closure_checks=actual_world_checks, last_measurement=world_input([]))
    assert run_actual_guards(e) == 'SIMULATION_PHASE_LIFT_FORBIDDEN'


def test_actual_single_finger_displacement_guard_remains_hard(actual_world_checks):
    e = environment()
    e.update(closure_checks=actual_world_checks, last_measurement=world_input([pair()]))
    assert run_actual_guards(e) is None
    e['before'] = .002
    e['data'].time = .004
    e['finger_tracking'].observe(step=2, simulation_time_sec=.004,
        phase='COMPLIANT_CLOSE', error_m=e['finger_error'])
    e['last_measurement'] = world_input([pair()], [.00201, 0., 0.])
    assert run_actual_guards(e) == 'MUJOCO_CONTACT_FAILED_SINGLE_FINGER_DISPLACEMENT'


def actual_prewrite_nodes():
    """Take the actual two raising guards, not a reimplementation."""
    tree = ast.parse(WORKER.read_bytes())
    result = []
    for node in ast.walk(tree):
        if (isinstance(node, ast.If) and len(node.body) == 1
                and isinstance(node.body[0], ast.Raise)
                and constants(node) & {'CONTROLLER_REWROTE_DYNAMIC_STATE', 'CONTROL_LIMIT'}):
            result.append(node)
    assert len(result) == 2, 'original prewrite gate shape changed: review extraction'
    return sorted(result, key=lambda node: node.lineno)


@pytest.mark.parametrize('kind,expected', [
    ('qpos_rewrite', 'CONTROLLER_REWROTE_DYNAMIC_STATE'),
    ('qvel_rewrite', 'CONTROLLER_REWROTE_DYNAMIC_STATE'),
    ('nonfinite_ctrl', 'CONTROL_LIMIT'), ('lower_ctrl', 'CONTROL_LIMIT'),
    ('upper_ctrl', 'CONTROL_LIMIT'),
])
def test_actual_prewrite_controls_and_dynamic_state_gate_unchanged(kind, expected):
    data = NS(qpos=np.zeros(8), qvel=np.zeros(8), ctrl=np.zeros(8))
    e = dict(np=np, data=data, before_q=data.qpos.copy(), before_v=data.qvel.copy(),
        model=NS(actuator_ctrlrange=np.tile([-1., 1.], (8, 1))))
    if kind == 'qpos_rewrite': data.qpos[0] = .001
    elif kind == 'qvel_rewrite': data.qvel[0] = .001
    elif kind == 'nonfinite_ctrl': data.ctrl[0] = float('nan')
    elif kind == 'lower_ctrl': data.ctrl[0] = -1.01
    elif kind == 'upper_ctrl': data.ctrl[0] = 1.01
    else: raise AssertionError(kind)
    module = ast.fix_missing_locations(ast.Module(body=deepcopy(actual_prewrite_nodes()), type_ignores=[]))
    with pytest.raises(RuntimeError, match='^' + expected + '$'):
        exec(compile(module, str(WORKER), 'exec'), e)


@pytest.mark.parametrize('field', ['qpos', 'qvel'])
def test_actual_poststep_nonfinite_state_is_still_rejected(field, tmp_path):
    tree = ast.parse(WORKER.read_bytes())
    nodes = [node for node in ast.walk(tree)
        if isinstance(node, ast.If) and len(node.body) == 2
        and isinstance(node.body[-1], ast.Raise) and 'NONFINITE_STATE' in constants(node)]
    assert len(nodes) == 1, 'actual finite state guard changed: review extraction'
    data = NS(qpos=np.zeros(8), qvel=np.zeros(8), qacc=np.zeros(8), ctrl=np.zeros(8))
    getattr(data, field)[0] = float('nan')
    env = dict(np=np, data=data, directory=tmp_path)
    code = ast.fix_missing_locations(ast.Module(body=deepcopy(nodes), type_ignores=[]))
    with pytest.raises(RuntimeError, match='^NONFINITE_STATE$'):
        exec(compile(code, str(WORKER), 'exec'), env)
    assert (tmp_path / 'nonfinite_state.npz').is_file()


@pytest.mark.parametrize('termination', ['FINGER_TRACKING_ERROR', 'WALL_BUDGET', 'completed'])
def test_actual_world_result_never_turns_other_termination_into_endpoint_success(actual_world_checks, termination):
    actual_world_checks.observe(world_input([]), np.array([0., 1., 0.]), 'COMPLIANT_CLOSE')
    result = actual_world_checks.result({'constructed_not_original_endpoint': True}, termination)
    assert result['closure_component_verified'] is False
    assert result['simulation_phase_success'] is result['full_task_success'] is None


@pytest.mark.parametrize('warning,time_sec,mimic,expected,observed', [
    (True,0.,0.,'MUJOCO_NUMERICAL_INSTABILITY',0),
    (True,.002,0.,'MUJOCO_NUMERICAL_INSTABILITY',0),
    (False,0.,0.,'SIMULATION_CLOCK_RESET',0),
    (False,.002,.00050001,'FINGER_MIMIC_RESIDUAL',1),
])
def test_actual_annotation_order_preserves_original_first_failure(warning,time_sec,mimic,expected,observed):
    tree = ast.parse(WORKER.read_bytes())
    nodes = [n for n in ast.walk(tree) if isinstance(n,ast.If)
        and any(isinstance(x,ast.Call) and isinstance(x.func,ast.Attribute)
                and x.func.attr=='observe' and isinstance(x.func.value,ast.Name)
                and x.func.value.id=='finger_tracking' for x in ast.walk(n))]
    # An enclosing condition can contain the call too. The direct owner is the
    # smallest conditional whose body assigns the per-row tracker annotation.
    nodes = [n for n in nodes if len(n.body)==1 and isinstance(n.body[0],ast.Assign)
        and 'closure_finger_tracking' in constants(n)]
    assert len(nodes)==1
    e = environment()
    e.update(finger_tracking=Tracking(timestep_sec=.002),total_steps=1,
        last_measurement={},warnings=['constructed warning'] if warning else [],mimic_residual=mimic)
    e['data'].time=time_sec
    code=ast.fix_missing_locations(ast.Module(body=deepcopy(nodes),type_ignores=[]))
    exec(compile(code,str(WORKER),'exec'),e)
    assert run_actual_guards(e)==expected
    assert e['finger_tracking'].samples==observed
    if not observed:
        r=e['finger_tracking'].report(physical_steps=1,world_checked_steps=0,world_closing_steps=0)
        assert r['counterfactual_strict_finger_predicate_passed'] is None
        assert r['stability_qualification_eligible'] is False
