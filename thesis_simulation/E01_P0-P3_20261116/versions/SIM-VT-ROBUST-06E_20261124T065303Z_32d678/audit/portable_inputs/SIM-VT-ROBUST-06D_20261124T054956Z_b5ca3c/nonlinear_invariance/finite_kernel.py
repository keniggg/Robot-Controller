"""Compute greatest positively invariant subset of the actual finite enumerated 24D state/reference set."""
import collections
import numpy as np
from common import *
with np.load(C/'interval_transition/finite_states.npz') as f:first=f['frozen'];refs=f['references']
with np.load(N/'extended_graph.npz') as f:extended=f['states']
with np.load(N/'finite_set_counterexamples.npz') as f:extra=f['y']
ys=np.concatenate((first,extended,extra[:,None,:]),axis=1)
assert ys.shape==(247,449,24)
transition={}
for r,seq in zip(refs,ys):
    ctrl=r.tobytes()
    for x,y in zip(seq[:-1],seq[1:]):
        src=(ctrl,x.tobytes());dst=(ctrl,y.tobytes())
        existing=transition.setdefault(src,dst)
        assert existing==dst
def distance(key):
    order={};x=key
    while x not in order and x not in escape and x in transition:
        order[x]=len(order);x=transition[x]
    if x in order or escape.get(x,-1) is None:
        for k in order:escape[k]=None
    else:
        steps=escape.get(x,0)
        for k in reversed(order):
            steps+=1;escape[k]=steps
escape={}
for key in transition:
    if key not in escape:distance(key)
assert len(escape)==len(transition)
out=[dict(last_reference_row=i,initial_member=True,steps_to_leave_finite_union=escape[(r.tobytes(),seq[0].tobytes())],
          first_suffix_in_candidate_which_forms_closed_cycle=(escape[(r.tobytes(),seq[0].tobytes())] is None)) for i,(r,seq) in enumerate(zip(refs,ys))]
csvout(N/'finite_kernel_rows.csv',out)
dump(N/'greatest_finite_invariant_subset.json',dict(discrete_reference_states=len(set(r.tobytes() for r in refs)),
   total_edges_checked_with_duplicates=247*448,distinct_source_vertices=len(transition),distinct_vertices_with_complete_successor= len(transition),
   size_of_greatest_positive_invariant_subset=sum(x is None for x in escape.values()),complete_invariant_source_rows=sum(r['first_suffix_in_candidate_which_forms_closed_cycle'] for r in out),
   max_edges_to_exit_finite_candidate=max(x for x in escape.values() if x is not None),
   min_edges_to_exit_finite_candidate=min(x for x in escape.values() if x is not None),
   equality='bitwise eight positions, eight velocities, eight warmstart values and eight frozen commands, equality enabled; same autonomous model',
   method='Deterministic functional graph; recursively delete states with a successor outside the union or a deleted vertex. Remaining cycles plus their trapped predecessor trees give the greatest subset.',
   scope='leaving this finite list does not imply exit from the continuous ellipsoid or geometric domain',integrations=0))
