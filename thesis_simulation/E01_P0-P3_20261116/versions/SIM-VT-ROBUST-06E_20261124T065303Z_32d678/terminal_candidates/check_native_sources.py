"""Verify source identities and scope of candidate CRB and bias rounding certificates."""
from base import *
def main():
 bs=E.parent/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
 entries=[(bs,'interval_transition/interval_coverage.json','status','real-model + one exact start edge'),(bs,'interval_transition/first_boundary.json','prefix_scope','singleton starting boundary'),
 (C,'interval_transition/finite_coverage.json','float_domain','finite binary64 source nodes only'),(C,'soft_constraint_energy/moving_body_graph_certificate.json','scope','finite source graph energy envelope'),
 (D,'admission/whole_mass_certificate.json','native_CRB_intermediate_floating_rounding_bounds','explicit null for native CRB intermediate arithmetic'),(D,'nonlinear_invariance/global_real_enclosure.json','native_solver_remainder','analytic real mechanics; no uniform native transfer'),(E,'nonlinear_invariance/native_slice_extended.json','covered_axes','positive-width warm only and fixed q,v'),(E,'nonlinear_invariance/native_binary_tiles.json','scope','small exhaustive binary64 tiles'),
 (E,'interval_branch_bound/branch_summary.json','sets','enclosed ideal real 2 ms map; native_status UNKNOWN for all five runs')]
 out=[]
 for parent,name,key,reason in entries:
  src=(sealed(parent,name) if parent!=E else parent/name);r=get(src);assert key in r
  val=r[key];val=[(x['candidate'],x['native_status']) for x in val] if key=='sets' else val
  out.append(dict(source=str(src),sha256=sha(src),field=key,value=val,reason=reason,whole_native_mass_bias_error_enclosure=False))
 table(T/'previous_native_coefficient_evidence.csv',out)
 d=get(T/'warm_all8_native_receipt.json')
 save(T/'native_coefficient_scope.json',dict(fiber_count=d['actual_native_static_forward_calls'],all_eight_dimensional_warm_ranges_selected=d['identified_warm_fibers'],all_247_ref_rows=True,whole_terminal_q_v_native_coefficient_error_proved=False,scope_table=sha(T/'previous_native_coefficient_evidence.csv'),mathematical_conditional_result=sha(T/'warm_selector_transfer.csv'),state_fiber_result=sha(T/'warm_all8_native_receipt.json'),equality_source=sha(D/'admission/equality_submap_certificate.json')))
if __name__=='__main__':main()
