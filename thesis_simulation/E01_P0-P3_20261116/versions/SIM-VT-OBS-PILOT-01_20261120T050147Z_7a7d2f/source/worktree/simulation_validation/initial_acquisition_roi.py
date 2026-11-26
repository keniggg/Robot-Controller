"""Simulation-only initial search extent, bound to the original source AST.

The user permits a fully visible unknown object anywhere inside the image.
The original initial segmentation circle precedes the target-intent selector,
so changing only that selector cannot see an off-center instance. This variant
changes one search-domain expression; all measured segmentation/quality/support
functions and locked-target calls remain original. No private world input.
"""
import ast
import hashlib
import inspect
from pathlib import Path
import textwrap
from types import FunctionType

from .evidence import reference, write_new


POLICY = 'full_frame_initial_search_then_unchanged_unique_interior_intent'
EXPECTED = 'radius <= 155 * scale if target_position_base is None else np.ones(depth.shape, bool)'


def make_variant(fallback):
    original = fallback.__globals__['segment']
    source = textwrap.dedent(inspect.getsource(original))
    tree = ast.parse(source)
    definitions = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
    if len(definitions) != 1 or definitions[0].name != 'segment':
        raise ValueError('unexpected original segmentation definition')
    matches = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
               and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name)
               and n.targets[0].id == 'roi']
    expected = ast.parse(EXPECTED, mode='eval').body
    if len(matches) != 1 or ast.dump(matches[0].value) != ast.dump(expected):
        raise ValueError('original initial ROI expression changed; review required')
    before_ast = ast.dump(tree, include_attributes=False)
    old_value = matches[0].value
    matches[0].value = ast.copy_location(ast.parse('np.ones(depth.shape, bool)', mode='eval').body, old_value)
    ast.fix_missing_locations(tree)
    derived_ast = ast.dump(tree, include_attributes=False)
    namespace = dict(original.__globals__)
    exec(compile(tree, __file__, 'exec'), namespace)
    expanded = namespace['segment']
    # Restore and compare the complete AST, not a count of changed lines.
    matches[0].value = old_value
    if ast.dump(tree, include_attributes=False) != before_ast:
        raise ValueError('unexpected segmentation change beyond the initial search domain')

    def dispatch(*args, **kwargs):
        target = kwargs.get('target_position_base', args[4] if len(args) > 4 else None)
        return (expanded if target is None else original)(*args, **kwargs)

    globals_copy = dict(fallback.__globals__, segment=dispatch)
    derived = FunctionType(fallback.__code__, globals_copy, fallback.__name__,
                           fallback.__defaults__, fallback.__closure__)
    derived.__kwdefaults__ = fallback.__kwdefaults__
    derived._simulation_initial_roi_policy = POLICY
    return derived, dict(policy=POLICY, original_segment=reference(inspect.getfile(original)),
        original_function_source_sha256=hashlib.sha256(source.encode()).hexdigest(),
        derived_ast_sha256=hashlib.sha256(derived_ast.encode()).hexdigest(),
        replacement=dict(original=EXPECTED, derived='np.ones(depth.shape, bool)'),
        changed_ast_assignments=1, original_locked_segment_retained=True,
        support_ring_and_thresholds_unchanged=True, initial_interior_selection_required=True,
        physical_parameters_changed=False, object_truth_used=False, motion_authorized=False)


def install(module, output):
    original = module.segment_with_support_fallback
    derived, audit = make_variant(original)
    output = Path(output); output.mkdir()
    write_new(output/'configuration.json', dict(schema=1, **audit,
        implementation=reference(__file__), production_source_modified=False))
    module.segment_with_support_fallback = derived
    def restore():
        module.segment_with_support_fallback = original
    return restore
