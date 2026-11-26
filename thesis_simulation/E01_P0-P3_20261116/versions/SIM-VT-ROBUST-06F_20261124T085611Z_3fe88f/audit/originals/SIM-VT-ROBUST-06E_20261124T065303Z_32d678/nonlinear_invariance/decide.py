"""Bind the actual native evidence independently from finite prefix acceptance."""
from pathlib import Path
import sys,math
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06e import *
s=get(R/'terminal_candidates/terminal_selection.json')
branch=get(R/'interval_branch_bound/branch_summary.json')
g=next(r for r in branch['sets'] if r['candidate']=='A_32')
sub=rows(R/'interval_branch_bound/native_cell_bounds.csv')
feas=[r for r in sub if r['candidate']=='A_32' and r['proof_status']!='EMPTY_PROVED' and r['terminal_leaf']=='True']
assert len(feas)==1 and int(feas[0]['strip'])==5 and feas[0]['all_servos_unsaturated']=='True'
tiles=get(R/'nonlinear_invariance/native_binary_tiles.json');slices=get(R/'nonlinear_invariance/native_slice_extended.json');p1=get(R/'terminal_candidates/native_point_summary.json')
source=['terminal_candidates/terminal_selection.json','terminal_candidates/terminal_counterexamples.csv','terminal_candidates/solver_channel_budget.json','terminal_candidates/warm_selector_conditional.json','terminal_candidates/terminal_candidate_certificates/A_linear.json','nonlinear_invariance/compiled.json','nonlinear_invariance/native_slice_extended.json','nonlinear_invariance/native_binary_tiles.json','interval_branch_bound/branch_summary.json','interval_branch_bound/native_cell_bounds.csv','interval_branch_bound/generators.json','terminal_candidates/selected_shape_definition.json']
put('nonlinear_invariance/native_inclusion.json',dict(candidate=s['selected_candidate'],terminal_set_hash=s['terminal_set_hash'],selected_candidate=s['selected_candidate'],model_hash=s['model_and_source_ids']['model_hash'],native_full_domain_status='BLOCKED',status='BLOCKED',full_native_invariance_proved=False,terminal_invariance_proved=False,permitted_native_steps=0,native_remainder_upper=None,native_containment_margin=None,
 real_map='2 ms implicitfast-shaped discrete real arithmetic, exact constrained quadratic optimum, exact arithmetic mass/bias; constant yaw-reference translation',global_real_status=g['global_real_status'],real_remainder_cost_upper=g['real_cost_max'],real_budget_lower=g['budget'],
 original_eight_strips=list(range(8)),selected_nonempty_strip=5,selected_unresolved_full_dimension_cells=len(feas),selected_full_dimensional_native_cells_certified=0,selected_native_equality_geometry=feas[0]['physical_equality_sum'],all_eight_servos_unsaturated=all(r['all_servos_unsaturated']=='True' for r in sub if r['proof_status']!='EMPTY_PROVED'),
 exhaustive_native_microtiles={'tiles_in_selected_domain':sum(r['status'].startswith('PASS') for r in tiles['tiles']),'total_tiles':len(tiles['tiles']),'all_inputs_per_tile':256,'fixed_axes':16,'moving_axes':8},
 warm_only_native_fiber_inclusions_larger_A=slices['positive_width_native_inclusions'],simplification_counterexamples=rows(R/'terminal_candidates/terminal_counterexamples.csv'),
 true_escape_of_selected_A_R32_confirmed=False,unknown_does_not_imply_escape=True,
 missing=['all-input transfer from compiled mass, bias, servo, and constraint generation to the real enclosure','rounding and all finite Newton Cholesky/line-search/exit alternatives across the 24-dimensional domain','a joint W-norm bound covering coefficient, solver and detached 2 ms update together'],evidence={f:sha(R/f) for f in source}))
