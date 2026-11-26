"""Consolidate scoped receipts without changing receipts already bound to prefix decisions."""
from io06e import R, V, sha, rows, get, put, tab
from collections import Counter
from pathlib import Path

old=rows(R/'terminal_candidates/unresolved_8_strips.csv')
primary=rows(R/'interval_branch_bound/cells.csv')
native={r['id']:r for r in rows(R/'interval_branch_bound/native_cell_bounds.csv')}
selected={r['strip']:r for r in primary if r['candidate']=='A_32' and r['terminal_leaf']=='True'}
striprows=[]
for earlier in old:
    num=earlier['strip']; new=selected[num]; local=native[new['id']]
    striprows.append(dict(original_zero_based_strip=num,original_lower_m=earlier['lower_m'],
        original_upper_m=earlier['upper_m'],source_prior_status=earlier['original_after_geometric_screen'],
        selected='A_R/32',selected_node=new['id'],input_sha256=new['input_set_hash'],
        output_sha256=new['output_set_hash'],selected_status=new['status'],
        actual_common_sum_m=local['physical_equality_sum'],real_cost_upper=new['real_cost_upper'],
        real_cost_budget=new['budget'],real_cost_margin=new['containment_margin'],
        whole_native_status='UNKNOWN' if num=='5' else 'EMPTY_PROVED',
        supplemental_whole_native_cells_resolved=0,
        conditional_solver='see nonlinear_invariance/native_newton_transfer.json' if num=='5' else 'empty',
        proof_method='correlated 24D ellipsoid support; outward real Taylor and native coefficient bounds'))
tab('interval_branch_bound/final_eight.csv',striprows)

artifacts=[
    'nonlinear_invariance/native_inclusion.json','nonlinear_invariance/native_binary_tiles.json',
    'nonlinear_invariance/native_slice_extended.json','nonlinear_invariance/near_stationary_receipt.json',
    'nonlinear_invariance/native_newton_warm_boxes.json','nonlinear_invariance/native_microcell_certificate.json',
    'nonlinear_invariance/native_microcell_enumeration.json','nonlinear_invariance/native_newton_allwarm.json',
    'nonlinear_invariance/native_newton_transfer.json','nonlinear_invariance/native_newton_complement.json',
    'terminal_candidates/solver_channel_budget.json','terminal_candidates/terminal_counterexamples.csv',
    'terminal_candidates/selected_shape_definition.json','terminal_candidates/terminal_selection.json',
    'interval_branch_bound/branch_summary.json','interval_branch_bound/native_solver_cover.json',
    'interval_branch_bound/final_eight.csv']
put('nonlinear_invariance/final_evidence.json',dict(candidate='A_R/32',
    selected_shape_sha256=sha(R/'terminal_candidates/selected_shape_definition.json'),
    original_root_count=8,empty_roots=7,unresolved_original_root_zero_based=[5],
    feasible_equality_sum_m=[9.144242648739085e-7,9.710275493510947e-7],
    discrete_real_containment='PASS',whole_native_containment='BLOCKED_PROOF_UNKNOWN',
    proved_escape_of_selected_set=False,native_microcell_qv_pairs=65536,
    microcell_scope='One-step inclusion from an explicitly bounded subset into the candidate; not self-invariance.',
    warm_solver_fixed_qv_scope='All eight warm coordinates in projected domain for the archived microcell coefficients.',
    full_dimension_solver_scope='Conditional on pointwise native/ideal coefficients. Residual concerns same stored coefficients.',
    outstanding=['certified native-versus-ideal CRB and recursive free-force generation over the correlated domain',
                 'effect of coefficient transfer on final state norm',
                 'remaining implicitfast binary factorization and integration tail joint norm budget'],
    permitted_native_steps=0,local_bindings={name:sha(R/name) for name in artifacts}))
parents=get(R/'audit/baseline_terminal_manifest.json')['parent_sha256sums']
for name,expected in parents.items():
    assert sha(V/name/'SHA256SUMS')==expected
inventory=['audit/baseline_terminal_manifest.json','terminal_candidates/terminal_selection.json',
    'interval_branch_bound/final_eight.csv','nonlinear_invariance/final_evidence.json',
    'prefix_final_audit/final_coverage.json','wallclock_watchdog/receipt.json',
    'bench_single_axis/preflight_receipt.json','tests/combined_faults.csv','admission/decision.json',
    'phase2_data_preparation/missing_and_join_audit.json','figures/figure_manifest.json',
    'audit/portable_inputs.csv','reports/SIM-VT-ROBUST-06E_总体进度与首次积分准入.md']
put('experiment_manifest.json',dict(version=R.name,activity='zero-step computational proof and archive audit',
    parent_manifests=parents,outputs={name:sha(R/name) for name in inventory},
    runtime=dict(native_engine='MuJoCo 3.2.3',native_binary_sha256=get(R/'nonlinear_invariance/native_microcell_certificate.json')['native_binary'],
        design_scope='24 dimensions q8, v8, warm8; frozen reference; 2ms mathematical successor',
        correlated_oracle_source=sha(R/'interval_branch_bound/taylor.cpp'),
        adaptive_protocol_sha256=sha(R/'interval_branch_bound/protocol.json')),
    actual=dict(new_mujoco_steps=0,new_physical_trials=0,target_dispatches=0,real_hardware=0,
               new_rgbd=0,yolo_forwards=0,method_B_motions=0,training_runs=0),
    final_status='BLOCKED_AT_GLOBAL_NATIVE_INVARIANCE',first_integration_application=False,
    formal_M0_M6='HOLD',checksum_scope='SHA256SUMS indexes version payload; handoff/HANDOFF_SHA256SUMS indexes verified ZIPs and transfer receipts'))
