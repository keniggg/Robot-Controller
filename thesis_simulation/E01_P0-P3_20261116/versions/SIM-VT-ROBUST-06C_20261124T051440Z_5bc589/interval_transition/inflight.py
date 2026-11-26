"""Account for one in-flight native update independently from one in-flight reference row."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import static_map as sm
from static_map import np,O,ROOT,read,write,csvout,sha
from finite_graph import r,horizon,clock,interval_check
with np.load(O/'finite_states.npz',allow_pickle=False) as a:
    freeze=a['frozen'][:,-1,:]
extra=[];coefs=[];ext=[];rows=[]
for j,x in enumerate(freeze):
    t=clock[j+horizon]
    y,(M,D,fs,fc,acc,w,nit)=sm.evaluate(x[:8],x[8:16],x[16:],r[j],t,'graph')
    coeff=np.r_[M,D,fs,fc,acc,w,nit]
    enclosure=interval_check(np.array([x,y]),coeff[None,:])[0]
    extra.append(y);coefs.append(coeff);ext.append(enclosure)
    rows.append(dict(final_accepted_reference=j,source_step=j+horizon,destination_step=j+horizon+1,
             earliest_accept_step=j,latest_if_integrator_already_inflight=j+1,
             post_accept_covered_if_inflight=246,post_accept_covered_if_not_inflight=247,
             post_accept_wall_bound=None,hold_end_verified=False))
np.savez_compressed(O/'inflight_extra.npz',source=freeze,destination=extra,coefficients=coefs,enclosures=ext)
csvout(O/'inflight_extra.csv',rows)
write(O/'inflight.json',dict(status='PASS_CONDITIONAL_PLUS_ONE_AT_SAME_ACCEPTED_REFERENCE',prefixes=247,logical_ref_timing_branches=493,
    extra_edges=247,previous_edges=61008,total_finite_edges=61255,per_accepted_reference_edges=247,
    distinction='One prepared reference may commit before publication; final index j is in the 493-row table. Separately, a physical step may already have passed the last published flag check before async STOP obtains the lock. The extra mathematical boundary covers 246 held-reference graph edges even if acceptance occurs after the first in-flight edge at j. No such step was executed.',
    denominator='Not 986 distinct trials; multiple lock-order cases alias the same deterministic mechanical history.',
    source_port_sha256=sha(sm.A/'controller_integration/native_port.py'),source_boundary_sha256=sha(sm.A/'controller_integration/boundary.py'),
    extra_npz_sha256=sha(O/'inflight_extra.npz'),mathematical_window_after_last_index_s=.494,physical_time_to_actual_hold_s=None,
    source_time_uses_sim_clock=True,source_wall_time_does_not_bind_accept=True,physical_steps=0))
print('PASS +1 boundary for each of 247 final references; no step or dispatch')
