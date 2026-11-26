"""Rebind inherited files and reduce old common-mode slabs using exact ellipsoid support."""
from base import *
import numpy as np
def main():
 names=['terminal_sets/terminal_set_certificate.json','nonlinear_invariance/quiet_parameters.npz','nonlinear_invariance/quiet_probe_states.npz','nonlinear_invariance/quiet_probe_receipt.json','nonlinear_invariance/quiet_probes.csv','nonlinear_invariance/global_real_cells.csv','nonlinear_invariance/global_real_enclosure.json','prefix_coverage/247_prefixes.csv','prefix_coverage/493_branches.csv','prefix_coverage/986_predicate_intervals.csv','admission/equality_submap_certificate.json','admission/whole_mass_certificate.json','settling_criteria/policy.json']
 paths={r:sealed(D,r) for r in names};ids={k:sha(p) for k,p in paths.items()}
 cert=get(paths[names[0]]);state=get(paths[names[3]])
 assert len(readrows(paths[names[4]]))==591 and state['calls_static']==591
 for rel,k in zip(names[7:10],[247,493,986]):assert len(readrows(paths[rel]))==k
 with np.load(paths[names[1]]) as f: center=f['center'];psha=hashlib.sha256(f['B_policy_scaled_P'].tobytes()).hexdigest()
 inputs={**cert['identity'],'terminal_set_hash':ids[names[0]],'prefix_manifest_hash':ids[names[7]],'branch_manifest_hash':ids[names[8]],'inflight_manifest_hash':ids[names[9]]}
 save(T/'baseline_terminal_manifest.json',dict(identities=inputs,files=ids,terminal_set='B_policy_scaled',center=center.tolist(),center_rule='replace q1 by each frozen q1 reference',P_binary64_row_major_sha256=psha,radius=1,probes=591,prefixes=247,branches=493,inflight=986,geometry='85-pair source certificate only; no new geometry search'))
 support={(r['form'],r['observable']):r for r in readrows(T/'component_support.csv')}
 model_bounds=get(paths[names[10]])['signed_position_residual_m'];A=list(map(float,[support['A','equality_q']['lower'],support['A','equality_q']['upper']]))
 warm=[[float(support['D','warm'+str(i)][k]) for k in ['lower','upper']] for i in range(8)]
 diff=[float(support['D','diff_q'][k]) for k in ['lower','upper']]
 rows=[];gaps=[]
 for rec in readrows(paths[names[5]]):
  j=int(rec['cell']);l,h=float(rec['e_lower_m']),float(rec['e_upper_m'])
  ilo,ihi=max(l,model_bounds[0]),min(h,model_bounds[1]);empty=ilo>ihi
  alo,ahi=max(l,A[0]),min(h,A[1]);aempty=alo>ahi
  rows.append(dict(strip=j,lower_m=l,upper_m=h,old_exact_support_intersection_lower=None if empty else ilo,old_exact_support_intersection_upper=None if empty else ihi,
     common_mode_m=None if empty else json.dumps([ilo/2,ihi/2]),differential_mode_m=None if empty else json.dumps(diff),warmstart_range_qacc_8=None if empty else json.dumps(warm),
     conditional_range_meaning='old full 24D D-form outer support, projected to (qR-qL)/2 and qacc_warmstart, coupled within each strip; not independently attainable',
     involved='q8,v8,warm8, e=qL+qR',previous_real_cost_upper=rec['true_schur_real_upper'],cost_budget=rec['sufficient_cap'],old_failure='outer independent-force/mass overestimation and no full finite Newton or native rounding envelope',
     minimum_required_width='0 additional' if empty else 'undetermined; scalar width alone cannot bound the 23 remaining directions',
     exact_native_exit_witness='none observed',original_after_geometric_screen='EMPTY' if empty else 'REMAINDER_OPEN',new_A_after_support='EMPTY' if aempty else 'NONEMPTY_INTERSECTION',
     new_A_lower=None if aempty else alo,new_A_upper=None if aempty else ahi,next_proof='prune by support' if empty else 'correlated directional Taylor enclosure, native finite solver bounds and directed residual cost'))
  gaps.append(dict(strip=j,old_proof='real outer residual exceeds budget; binary scope excluded',restored_domain=rows[-1]['original_after_geometric_screen'],new_A_domain=rows[-1]['new_A_after_support'],
       necessary_proof='only for nonempty subsets: full coupled 24D nonlinear native map over signed input, not one-dimensional force'))
 table(T/'unresolved_8_strips.csv',rows);table(T/'proof_gap_map.csv',gaps)
if __name__=='__main__':main()
