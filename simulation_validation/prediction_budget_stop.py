"""Stop an unclassifiable search tail after its original prediction budget.

Simulation-only, default off. No budget renewal, candidate approval, fake
unreachability or observation recovery is supplied. The original selection
driver records terminated_early and leaves its unchecked tail unclassified.
"""
import inspect
import json
import math
import os
from pathlib import Path
import time

from .evidence import reference, write_new


def exhausted_budget(node, now):
    if ((node._mode_selection or {}).get('mode') != 'unknown'
            or not (node._direct_strategy_selected()
                    or getattr(node, 'near_field_planning_active', False))):
        return None
    cfg = dict(getattr(node, 'mujoco_config', {}) or {})
    if not cfg.get('enabled', True) or not cfg.get('execution_gate_enabled', True):
        return None
    budget = getattr(node, '_direct_simulation_budget', None)
    token = (node._mode_selection['generation'], node._stream_generation, node._near_field_phase_id)
    if budget is None or budget['token'] != token:
        return None  # A different genuine owner retains original initialization.
    limit = int(getattr(node, 'mujoco_selection_max_candidates', 12))
    seconds = float(getattr(node, 'mujoco_selection_time_budget_sec', 80.))
    elapsed = now-budget['started']
    if not all(math.isfinite(x) for x in (now, seconds, elapsed)):
        raise ValueError('nonfinite original prediction budget')
    if budget['count'] >= limit or elapsed >= seconds:
        return dict(code='MUJOCO_SELECTION_BUDGET_EXHAUSTED', token=list(token),
            attempted_predictions=budget['count'], original_candidate_limit=limit,
            original_wall_budget_sec=seconds, elapsed_wall_sec=elapsed,
            reason='candidate_limit' if budget['count'] >= limit else 'wall_budget',
            unchecked_tail_classification='not_evaluated', motion_authorized=False,
            complete_contact_failure_claimed=False, deadline_extended=False)
    return None


def wrap_search(node, original, emit, clock=time.monotonic):
    def search(*args, **kwargs):
        check, continuation = original(*args, **kwargs)
        recorded = [False]
        def bounded_continuation():
            if not continuation():
                return False
            receipt = exhausted_budget(node, clock())
            if receipt is None:
                return True
            if not recorded[0]:
                emit(receipt);recorded[0] = True
            return False
        return check, bounded_continuation
    return search


def install(node, output, *, enabled=False, clock=time.monotonic,
            clock_domain='host_monotonic'):
    if not enabled:
        return lambda: None
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('prediction budget stop requires kernel isolation')
    if clock_domain not in ('host_monotonic', 'actual_physics_source') or not callable(clock):
        raise ValueError('explicit supported search budget clock required')
    output = Path(output);output.mkdir()
    original = node._direct_near_field_comparison_search
    write_new(output/'configuration.json', dict(schema=1,
        policy='stop_before_next_path_when_same_owner_prediction_budget_exhausted',
        original_source=reference(inspect.getfile(original)), variant=reference(__file__),
        budget_clock=clock_domain,
        legacy_wall_field_units='elapsed seconds in the declared budget clock',
        original_gates_changed=False, original_candidate_checker_unchanged=True,
        original_terminated_early_semantics=True, full_task_success=None))
    stream = (output/'events.jsonl').open('x', buffering=1)
    def emit(row):
        stream.write(json.dumps(dict(row, budget_clock=clock_domain,
            elapsed_budget_sec=row['elapsed_wall_sec']), allow_nan=False)+'\n')
    node._direct_near_field_comparison_search = wrap_search(node, original, emit, clock)
    def close():
        node._direct_near_field_comparison_search = original
        stream.close()
    return close
