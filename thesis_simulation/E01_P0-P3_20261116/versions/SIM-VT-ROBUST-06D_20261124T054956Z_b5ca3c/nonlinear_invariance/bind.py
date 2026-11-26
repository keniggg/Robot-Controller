"""Bind terminal candidate, exact proofs, uncovered branches and finite-membership identity."""
from common import *
name='B_policy_scaled'
s=read(N/'schur_certificates.json')['result'];p=read(N/'directed_point_certificates.json')['results'];member=rows(T/'membership_summary.csv')
fr=read(N/'greatest_finite_invariant_subset.json');real=read(N/'global_real_enclosure.json')
cex=rows(N/'quietness_counterexamples.csv');point=read(N/'point_reproduction.json')
roster=[]
for r in member:
    k=r['candidate'];v=s[k];a=p[k];roster.append(dict(candidate=k,route='original Schur' if k.startswith('A_') else 'discounted Schur',
      rows_with_covered_suffix=r['rows_with_covered_suffix'],last_suffix_boundary=r['latest_suffix'],within_original_geometry=v['geometry_support_pass'],
      all_speed_support=v['all_velocity_support_pass'],full_diameter_drift=v['all_peak_to_peak_drift_support_pass'],linear_schur=v['minimum_positive_pivot_full_48_schur']>0,
      nonlinear_point_checks=a['rows'],point_cost_ratio_upper=a['upper_largest_point_cost_ratio'],invariant='UNPROVEN',selected=k==name))
roster.append(dict(candidate='C_indexed_finite_chain',route='exact finite graph stages',rows_with_covered_suffix=247,last_suffix_boundary=447,within_original_geometry=True,
                   all_speed_support='stage-specific',full_diameter_drift='stage-specific',linear_schur='n/a',nonlinear_point_checks=110656,
                   point_cost_ratio_upper=None,invariant='FALSE_AS_PERMANENT_TERMINAL',selected=False))
roster.append(dict(candidate='D_greatest_closed_finite_subset',route='exact set predecessor elimination',rows_with_covered_suffix=fr['complete_invariant_source_rows'],
                   last_suffix_boundary=None,within_original_geometry=True,all_speed_support='empty',full_diameter_drift='empty',linear_schur='n/a',nonlinear_point_checks=fr['distinct_source_vertices'],
                   point_cost_ratio_upper=None,invariant='EMPTY_KERNEL',selected=False))
csvout(T/'terminal_set_candidates.csv',roster)
out=[dict(candidate=r['candidate'],event=r['property'],violation=r['value'],limit=r['limit'],units='rad/s or m/s according to named axis',impact=r['error'],source='nonlinear_invariance/quietness_counterexamples.csv') for r in cex]
out += [dict(candidate='parent_rectangle',event='J1 outward',violation=point['rectangle_delta_rad'],limit=0,units='rad',impact='image outside rectangle',source='nonlinear_invariance/point_reproduction.json'),
        dict(candidate='A_original_P_R',event='old scalar remainder bound',violation=point['largest_single_bound_ratio'],limit=1,units='dimensionless ratio',impact='sufficient criterion false, not a set exit',source='nonlinear_invariance/point_reproduction.json'),
        dict(candidate='A_original_P_R',event='new weighted Schur witness',violation=p['A_original_P_R']['lower_largest_point_cost_ratio'],limit=1,units='dimensionless ratio',impact='sufficient criterion false, not a set exit',source='nonlinear_invariance/directed_probe_forms.csv'),
        dict(candidate='C_indexed_finite_chain',event='last images outside finite union',violation=point['last_successors_not_in_full_recorded_finite_sets'],limit=0,units='rows among 247',impact='finite union is not invariant',source='nonlinear_invariance/finite_set_images.csv')]
csvout(T/'terminal_counterexamples.csv',out)
assert s[name]['geometry_support_pass'] and s[name]['all_velocity_support_pass'] and s[name]['all_peak_to_peak_drift_support_pass'] and s[name]['equality_residual_support_pass']
assert member[-1]['candidate']==name and member[-1]['latest_suffix']=='32'
files=[T/'selected_membership.npz',T/'terminal_reachability_by_prefix.csv',T/'terminal_set_candidates.csv',T/'terminal_counterexamples.csv',N/'quiet_parameters.npz',N/'schur_certificates.json',
       N/'all_axis_support.csv',N/'extended_graph.json',N/'global_real_enclosure.json',N/'greatest_finite_invariant_subset.json',N/'cycle_search.json',
       N/'point_reproduction.json',N/'directed_point_certificates.json',D/'admission/equality_submap_certificate.json',D/'settling_criteria/policy.json']
bound=read(C/'geometry_binding/binding.json')
dump(T/'terminal_set_certificate.json',dict(status='PARTIAL_FINITE_DOMAIN_AND_ENTRY',admission='BLOCKED',selected_candidate=name,
      state_coordinates=['q8','v8','warmstart8'],constant_coordinates='one of 243 distinct reference vectors in 247 source rows, eq_active true, STOP latched',
      full_native_invariance_proved=False,full_native_invariance='UNPROVEN',terminal_invariance_proved=False,complete_native_invariant_candidates=0,
      selection='Only evaluated nonempty correlated candidate with full policy geometry, speed, common/differential, residual and two-state drift support; all 247 exact fibers have a suffix; nonlinear closure is still open.',
      candidate_parameters_sha256=sha(N/'quiet_parameters.npz'),membership_sha256=sha(T/'selected_membership.npz'),policy_sha256=sha(D/'settling_criteria/policy.json'),
      identity={k:bound[k] for k in ['model_hash','scene_hash','equilibrium_hash','local_domain_hash','controller_hash','path_hash','source_state_hash']},
      radius=1.0,discount_rate=.9925,certified_linear_gamma=s[name]['rho'],all_z_and_e_schur_verified=True,whole_ellipsoid_state_policy_bounds=True,
      required_full_set_quadratic_remainder_upper=s[name]['global_schur_budget_lower'], actual_full_native_quadratic_remainder_upper=None,
      point_only_maximum_cost_over_budget=p[name]['upper_largest_point_cost_ratio'],native_directional_witnesses_selected=591,
      conservative_real_only_cells=real['real_exact_schur_cell_count'],remaining_unproven_real_cells=real['unresolved'],
      greatest_finite_invariant_kernel_size=fr['size_of_greatest_positive_invariant_subset'],
      mathematical_finite_entry_prefixes=247,freeze_rows_already_inside=176,maximum_entry_relative_steps=32,maximum_entry_s=.064,
      last_covered_relative_boundary=447,mathematical_edges_with_06C=110655,extended_edges=49400,
      physical_integrations=0,physical_trials=0,executions=0,evidence_sha256={str(f.relative_to(D)):sha(f) for f in files}))
