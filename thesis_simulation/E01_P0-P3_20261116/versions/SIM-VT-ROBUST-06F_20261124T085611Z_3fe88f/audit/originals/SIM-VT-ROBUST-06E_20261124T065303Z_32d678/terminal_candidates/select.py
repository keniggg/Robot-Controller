"""Bind conditional selection to full-set analytic receipts and directed 247x448 archive membership."""
from base import *
import numpy as np,math
def main():
 receipts=get(E/'interval_branch_bound/branch_summary.json');real={o['candidate']:o for o in receipts['sets']};p=real['A_32']
 assert p['global_real_status']=='PASS' and p['native_status']=='UNKNOWN' and p['feasible_unclosed_native_leaves']==1
 old=get(T/'native_point_summary.json')['candidates'];other={r['candidate']:r for r in readrows(T/'membership_summary.csv')};x=np.load(T/'selected_membership.npz');lo=x['lower'];hi=x['upper'];data=[]
 for name,base,scale,actual in [('A','A',1.,'A'),('B','B',1.,None),('C','C',1.,None),('D','D',1.,'D'),('A_R8','A',1/8,'A_8'),('A_R16','A',1/16,'A_16'),('A_R32','A',1/32,'A_32')]:
  if scale==1:
   baseinfo=other[base];at=int(baseinfo['at_freeze']);latest=int(baseinfo['latest_suffix']);prefixes=int(baseinfo['prefix_sustained_finite'])
  else:
   flag=hi<=scale**2;assert np.all(flag|(lo>scale**2))
   suffix=np.logical_and.accumulate(flag[:,::-1],axis=1)[:,::-1]
   at=int(flag[:,0].sum());prefixes=int(suffix.any(axis=1).sum());latest=int(suffix.argmax(axis=1).max())
  r=real.get(actual,{})
  data.append(dict(candidate=name,family=base,radius_scale=scale,freeze_rows=at,finite_sustained_prefixes=prefixes,latest_finite_suffix=latest,full_linear_contraction_or_conditional_transition=True,
    global_real_status=r.get('global_real_status','UNKNOWN'),real_cost_upper=r.get('real_cost_max'),real_sufficient_budget=r.get('budget'),real_norm_reserve=(math.sqrt(r['budget'])-math.sqrt(r['real_cost_max'])) if r else None,
    native_full_domain='UNKNOWN',directional_points=old[base]['points'] if scale==1 else None,known_native_set_exit=None,role='PRIMARY_CONDITIONAL' if name=='A_R32' else 'COMPARISON'))
 table(T/'terminal_candidate_comparison.csv',data)
 o=get(T/'A_R32_finite.json');idn=get(T/'baseline_terminal_manifest.json')['identities'];idn['prior_terminal_set_hash']=idn.pop('terminal_set_hash')
 shape_params=dict(name='A_R/32',P_key='A_P',W_key='A_W',radius_exact='1/32',squared_radius_exact='1/1024',centers='q8,v8,warm8; first q coordinate = frozen yaw reference',source_matrix_sha256=hashlib.sha256(np.load(T/'shapes.npz')['A_P'].tobytes()).hexdigest(),shapes_sha256=sha(T/'shapes.npz'),rho=.99625,reference_count=247)
 save(T/'selected_shape_definition.json',shape_params)
 sethash=sha(T/'selected_shape_definition.json')
 sources={str(pp.relative_to(E)):sha(pp) for pp in [T/'selected_shape_definition.json',T/'membership_A_R32.npz',T/'membership_identity.json',T/'membership_A_R32_prefix.csv',T/'solver_channel_budget.json',T/'terminal_candidate_comparison.csv',E/'interval_branch_bound/branch_summary.json',E/'interval_branch_bound/cells.csv',T/'terminal_candidate_certificates/A_linear.json']}
 save(T/'terminal_selection.json',dict(candidate='A_R/32',selected_candidate='A_R/32',analysis_id='A_R32',selected_shape=shape_params,terminal_set_hash=sethash,shape_hash=sethash,shapes_sha256=sha(T/'shapes.npz'),membership_relative_path='terminal_candidates/membership_A_R32.npz',membership_sha256=o['reduced_membership'],prior_membership_of_unit_A_retained='terminal_candidates/selected_membership.npz',source_graphs=get(T/'membership_identity.json')['sources'],
  global_real_invariance='PASS',full_native_invariance_proved=False,terminal_invariance_proved=False,full_native_invariance='UNKNOWN',status='PARTIAL',admission='BLOCKED',model_and_source_ids=idn,
  at_freeze=o['at_freeze'],finite_covered_prefixes=o['finite_entry'],maximum_entry_relative_steps=o['latest_entry'],max_entry_sim_s=.534,last_boundary=447,
  rationale='A_16 and A_32 both close correlated exact-real Schur cost. A_32 has the larger margin in W norm for the unaccounted native rounding and finite solver transfer; all 247 source rows retain a 200 ms finite dwell.',real_full_set_record=p,source_sha256=sources,permitted_native_steps=0))
if __name__=='__main__':main()
