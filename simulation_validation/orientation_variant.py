"""Explicit isolated candidate-ranking experiment, never a production edit.

Original exact IK, repeatability, FK, suffix, budget and collision checks remain
byte-for-byte intact. Only ordering of their already-solvable seeds changes.
"""
import difflib
import inspect
from pathlib import Path
import textwrap
from .evidence import reference,write_new


def install(output,parameters):
    if parameters.get('/grasp/unknown_approach_held_axes_feedforward_enabled') is not True:
        raise ValueError('contact-first experiment requires the existing held-axes approach mode')
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    original=MoveItPlanner._resolve_orientation_from_state
    before=textwrap.dedent(inspect.getsource(original))
    old='successes.sort(key=lambda item: (item[0], item[1], item[2]))'
    new='successes.sort(key=lambda item: (item[2], item[0], item[1]))'
    if before.count(old)!=1:raise ValueError('unexpected production orientation rank implementation')
    after=before.replace(old,new)
    output=Path(output);output.mkdir()
    path=output/'isolated_resolve_orientation.py';path.write_text(after)
    (output/'ranking_only.patch').write_text(''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),
        fromfile='original_production_method',tofile='isolated_contact_first_candidate')))
    context=dict(original.__globals__);exec(compile(after,str(path),'exec'),context)
    candidate=context['_resolve_orientation_from_state']
    MoveItPlanner._resolve_orientation_from_state=candidate
    write_new(output/'configuration.json',dict(schema=1,kind='isolated_algorithm_variant',
        name='contact_orientation_first',upstream=reference(inspect.getsourcefile(original)),
        candidate=reference(path),patch=reference(output/'ranking_only.patch'),
        reason='cost-first free pregrasp orientation may exceed downstream held-axes local capture orientation',
        changed='lexicographic rank: contact-to-anchor fraction, joint path cost, max joint delta',
        candidate_set_changed=False,thresholds_changed=False,safety_gates_changed=False,
        production_files_changed=False,hardware_deployment_allowed=False,
        proven_improvement=False))
    return lambda:setattr(MoveItPlanner,'_resolve_orientation_from_state',original)
