"""Opt-in isolated per-goal intersection with the unchanged native path cap.

The original configured-limit audit and raw parameter snapshot stay intact.
Only the outgoing path position tolerance expression changes; separate records
identify that derivative. This adds no geometry or hardware certification.
"""
import ast
import difflib
from functools import wraps
import hashlib
import inspect
from pathlib import Path
import textwrap
import threading

from .evidence import digest, reference, write_new
from .frozen_collision_replay import bound_output


POLICY = 'isolated_contact_linear_native_path_intersection_v1'
NATIVE_PATH_CAP_RAD = .09
WORKSPACE = Path(__file__).resolve().parents[1]
PRODUCER = WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_reference.py'
NATIVE = WORKSPACE/'src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_transport.hpp'
OBSERVATION = PRODUCER.with_name('observation_tracking_contract.py')
EXPECTED_SOURCES = {
    PRODUCER: '830f314a9e030dcc6040bbb3010c6046e3d1a55b191b27f869489d3222efea47',
    NATIVE: 'e604504b7b7857027cc21aaa22c58a52270ee5bb2b2117e569adbed71c993438',
    OBSERVATION: 'bf512d48178849ce9b576f7e7fc0dbb875449abb70a99c8fa51263315b9146e8',
}
EXPECTED_HANDLER_SHA256 = '01322efda3390481db6ec1d101bfd7a8645479747b5126069832f82933e56c29'
ORIGINAL = "position=_positive(row.get('trajectory'),'PATH')"
REPLACEMENT = "position=min(_positive(row.get('trajectory'),'PATH'), 0.09)"


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('contact tolerance candidate requires qualified isolated physical-time execution')


def verify_sources(original):
    if (getattr(original, '__isolated_contact_tolerance_candidate__', False)
            or Path(inspect.getsourcefile(original)).resolve() != PRODUCER):
        raise ValueError('original contact tolerance producer required')
    result = []
    for path, expected in EXPECTED_SOURCES.items():
        ref = reference(path)
        if ref['sha256'] != expected:
            raise ValueError('contact tolerance reviewed source changed: '+path.name)
        result.append(ref)
    return result


def transformed_source(original):
    """Exactly one validated PATH expression; all other source/AST retained."""
    before = textwrap.dedent(inspect.getsource(original))
    if hashlib.sha256(before.encode()).hexdigest() != EXPECTED_HANDLER_SHA256:
        raise ValueError('contact tolerance producer differs from reviewed function')
    if before.count(ORIGINAL) != 1 or REPLACEMENT in before:
        raise ValueError('contact tolerance path expression differs')
    after = before.replace(ORIGINAL, REPLACEMENT)
    if after.replace(REPLACEMENT, ORIGINAL) != before:
        raise ValueError('undeclared contact tolerance source change')
    tree = ast.parse(after)
    expression = ast.parse("min(_positive(row.get('trajectory'),'PATH'), 0.09)", mode='eval').body
    original_expression = ast.parse("_positive(row.get('trajectory'),'PATH')", mode='eval').body
    count = 0
    for node in ast.walk(tree):
        if isinstance(node, ast.keyword) and node.arg == 'position' and ast.dump(node.value) == ast.dump(expression):
            node.value = original_expression
            count += 1
    normalized = ast.dump(tree, include_attributes=False)
    if count != 1 or normalized != ast.dump(ast.parse(before), include_attributes=False):
        raise ValueError('candidate changed more than one path position expression')
    return before, after, dict(path_expression_changes=1, validation_before_intersection=True,
        all_other_ast_unchanged=True, raw_controller_snapshot_unchanged=True,
        original_audit_unchanged=True, normalized_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())


def _compiled(original, after, *, audit, filename):
    context = dict(original.__globals__)
    exec(compile(after, filename, 'exec'), context)
    copied = context[original.__name__]
    record = audit

    @wraps(original)
    def adapted(plan, audit, constraints, stop_duration, *, reference=None):
        goal = copied(plan, audit, constraints, stop_duration, reference=reference)
        if record is not None:
            record(dict(schema=1, policy=POLICY, accepted=True,
                reference_domain=audit['reference_domain'], trajectory_sha256=audit['trajectory_sha256'],
                original_audit_sha256=digest(audit), raw_controller_constraints_sha256=digest(constraints),
                joint_names=list(goal.trajectory.joint_names),
                configured_path_position_tolerance_rad=[float(constraints[n]['trajectory'])
                    for n in goal.trajectory.joint_names],
                selected_path_position_tolerance_rad=[t.position for t in goal.path_tolerance],
                native_path_cap_rad=NATIVE_PATH_CAP_RAD,
                native_source_sha256=EXPECTED_SOURCES[NATIVE],
                derivative_handler_sha256=hashlib.sha256(after.encode()).hexdigest(),
                raw_configuration_modified=False, original_audit_modified=False,
                trajectory_modified=False, source_timestamps_changed=False,
                execution_authorized=False, hardware_deployment_allowed=False))
        return goal

    adapted.__isolated_contact_tolerance_candidate__ = True
    return adapted


def derive(original, *, audit=None):
    """Pure component derivative; installation separately enforces task scope."""
    verify_sources(original)
    _, after, _ = transformed_source(original)
    return _compiled(original, after, audit=audit, filename='<isolated_contact_linear_tolerance>')


def install(output, *, enabled=False, qualified_phase=False, virtual_execution=False, task_clock='wall'):
    """Replace the producer only in this isolated process; return restore()."""
    validate_scope(enabled, qualified_phase=qualified_phase, virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled:
        return lambda: None
    root = bound_output()
    output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('contact tolerance output must bind the verified isolated experiment')
    from alicia_flexible_grasp.robot import contact_linear_reference as module
    original = module.bound_contact_linear_action_goal
    sources = verify_sources(original)
    before, after, proof = transformed_source(original)
    output.mkdir()
    target = output/'isolated_contact_linear_action_goal.py'
    target.write_text(after)
    patch = output/'contact_linear_tolerance.patch'
    patch.write_text(''.join(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
        fromfile='original_contact_linear_action_goal', tofile='isolated_contact_linear_action_goal')))
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, enabled=True, default='off',
        sources=sources, candidate=reference(target), adapter=reference(__file__), patch=reference(patch),
        proof=proof, original_handler_sha256=EXPECTED_HANDLER_SHA256,
        derivative_handler_sha256=hashlib.sha256(after.encode()).hexdigest(),
        native_path_cap_rad=NATIVE_PATH_CAP_RAD,
        scope=dict(qualified_phase=True, virtual_execution=True, task_clock='physics'),
        installation='isolated-process contact_linear_reference producer only',
        selected_limits_recording='separate typed records; original audit/raw snapshot unchanged',
        production_modified=False, physical_parameters_changed=False,
        native_receiver_modified=False, non_path_goal_fields_modified=False,
        trajectory_modified=False, source_timestamps_changed=False,
        hardware_deployment_allowed=False, full_task_success=None, physical_success=None))
    lock = threading.RLock()
    sequence = [0]
    active = [0]

    def record(row):
        with lock:
            sequence[0] += 1
            write_new(output/('%06d.json' % sequence[0]), row)

    copied = _compiled(original, after, audit=record, filename=str(target))

    @wraps(original)
    def installed(*args, **kwargs):
        with lock:
            active[0] += 1
        try:
            return copied(*args, **kwargs)
        finally:
            with lock:
                active[0] -= 1

    installed.__isolated_contact_tolerance_candidate__ = True
    module.bound_contact_linear_action_goal = installed

    def restore():
        with lock:
            if active[0] or module.bound_contact_linear_action_goal is not installed:
                raise RuntimeError('cannot restore active or replaced contact tolerance producer')
            module.bound_contact_linear_action_goal = original
    return restore
