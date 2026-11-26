"""Join proofs without recreating static data or changing parent evidence."""
import csv
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def read(name):return json.loads((ROOT/name).read_bytes())
def sha(name):return hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
parts=['discrete_energy_defect/route_A_certificate.json','soft_constraint_energy/whole_domain_storage.json',
       'discrete_energy_defect/first_native_energy.json','discrete_energy_defect/nonpassive_mathematical_witness.json',
       'interval_transition/first_boundary.json']
a,s,point,other,I=map(read,parts)
assert point['image_sha256']==sha(parts[4])
assert point['source_state_sha256']==s['source_state_sha256']==I['initial']
assert point['storage_bound_sha256']==sha(parts[1])
assert point['total_defect_J'][1]<0 and other['cases'][0]['interval_total_defect_J'][0]>0
assert I['certified_native_edges_from_exact_start']==1 and point['positive_defect_strict_upper_J']==0
phases=[('first_common_native_2ms_edge','VERIFIED',0.0,'same singleton for all STOP prefixes'),
        ('reference_running_after_common_edge','UNKNOWN',None,'remaining nominal transitions and moving safe set'),
        ('stop_pending','UNKNOWN',None,'includes any previously accepted row and arbitrary trigger boundary'),
        ('accept_to_reference_frozen','UNKNOWN',None,'no further post-latch reference variation; physical state can move'),
        ('arm_deceleration','UNKNOWN',None,'independent plant settlement condition missing'),
        ('finger_deceleration','UNKNOWN',None,'soft equality coupling and slider damping'),
        ('all_settled_and_finite_hold','UNKNOWN',None,'invariant holding band and finite horizon unresolved')]
with (HERE/'phase_energy_coverage.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['phase','native_energy_coverage','sum_positive_upper_J','scope']);w.writerows(phases)
out=dict(status='BLOCKED',whole_domain_restoring_storage='PROVED',reference_work_every_prefix_upper_J=a['max_signed_work_plus_recenter_J'],
    parent_native_target_J=a['old_native_target_J'],tightened_target_J=a['recomputed_conditional_target_J'],
    first_shared_native_edge_positive_defect_upper_J=0.0,first_shared_native_edge_defect_J=point['total_defect_J'],
    counterexample_to_boxwide_unconditional_monotonicity_J=other['cases'][0]['interval_total_defect_J'],
    counterexample_from_frozen_initial='UNKNOWN',cumulative_positive_defect_until_verified_hold_end_upper_J=None,
    qualified_actual_stopping_time_s=None,permitted_steps=0,physics_integrations=0,dispatches=0,
    intermediate_coverage_scope='This energy certificate proves edge 0 only; the separate interval route can contain later position images without certifying their positive energy defects.',
    evidence_sha256={k:sha(k) for k in parts+['discrete_energy_defect/reference_work_all_prefixes.csv',
               'discrete_energy_defect/phase_energy_coverage.csv','discrete_energy_defect/first_native_energy.csv','reports/P2_双指全域储能与离散能量.md']})
(HERE/'route_A_final.json').write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(out['status'],out['first_shared_native_edge_defect_J'],out['counterexample_to_boxwide_unconditional_monotonicity_J'])
