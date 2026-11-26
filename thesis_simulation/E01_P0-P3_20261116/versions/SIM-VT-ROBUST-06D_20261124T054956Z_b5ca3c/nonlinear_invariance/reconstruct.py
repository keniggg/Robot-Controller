"""Recompute prior point counterexamples and each terminal finite-fiber endpoint on static scratch data."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from common import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
import numpy as np
from fractions import Fraction as F
def main():
    b=read(C/'terminal_invariant/rectangle_counterexample.json')
    r=np.array(b['reference']);x=np.r_[b['encoded_q0'],b['encoded_v0'],np.zeros(8)]
    rect=sm.evaluate(x[:8],x[8:16],x[16:],r,0.)
    dq=F(float(rect[0]))-F(float(b['candidate_box_upper_q1_rad']))
    assert dq>0 and b['outward_on_J1_rad'][0]<=float(dq)<=b['outward_on_J1_rad'][1]
    prior=read(C/'terminal_invariant/ellipsoid_witness_result.json')
    with np.load(C/'terminal_invariant/ellipsoid_witness_points.npz') as z:
        ox=z['source'];oy=z['image'];orr=z['ref']
    reproductions=0
    for a,b in zip(ox,oy):
        v=sm.evaluate(a[:8],a[8:16],a[16:],orr,0.)
        assert v.tobytes()==b.tobytes();reproductions+=1
    with np.load(N/'extended_graph.npz') as z:ext=z['states']
    with np.load(C/'interval_transition/finite_states.npz') as z:first=z['frozen'];refs=z['references']
    states=np.concatenate((first,ext),axis=1);byref={}
    for i,ys in enumerate(states):byref.setdefault(refs[i].tobytes(),set()).update(y.tobytes() for y in ys)
    rows=[];last=[]
    for i in range(247):
        p=states[i,-1];v=sm.evaluate(p[:8],p[8:16],p[16:],refs[i],0.)
        is_new=v.tobytes() not in byref[refs[i].tobytes()]
        rows.append(dict(reference_row=i,terminal_boundary=447,input_hash=sm.vhash(p),successor_hash=sm.vhash(v),
            contained_in_same_reference_entire_finite_set=(not is_new),scope='terminal finite set includes all rows with bitwise equal reference'))
        last.append(v)
    csvout(N/'finite_set_images.csv',rows);np.savez_compressed(N/'finite_set_counterexamples.npz',x=states[:,-1],y=last,refs=refs)
    dump(N/'point_reproduction.json',dict(rectangle_delta_rad=float(dq),old_ellipsoid_sources_restored=reproductions,recomputed_images_byte_identical=reproductions,
        inherited_excess_points=prior['points_with_remainder_above_sufficient_threshold'],largest_single_bound_ratio=prior['largest_tested_remainder']['remainder_Pnorm_lo']/prior['sufficient_residual'],
        last_successors_not_in_full_recorded_finite_sets=sum(not r['contained_in_same_reference_entire_finite_set'] for r in rows),
        finite_set_input_rows=len(rows),total_native_static_queries=sm.coef_calls,integrations=0))
if __name__=='__main__':main()
