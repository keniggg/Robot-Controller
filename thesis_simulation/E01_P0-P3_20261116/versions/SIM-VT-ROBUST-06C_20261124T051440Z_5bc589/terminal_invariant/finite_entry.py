"""Directed membership of finite mathematical endpoints in the correlated terminal candidate."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'soft_constraint_energy'))
from shared import *
import numpy as np

def down(x):return np.nextafter(x,-np.inf)
def up(x):return np.nextafter(x,np.inf)
def add(a,b):return down(a[0]+b[0]),up(a[1]+b[1])
def prod(a,b):
    terms=np.stack([a[i]*b[j] for i,j in ((0,0),(0,1),(1,0),(1,1))])
    return down(terms.min(axis=0)),up(terms.max(axis=0))
def main():
    eq,path=design()
    shapes=ROOT/'terminal_invariant/ellipsoid_parameters.npz'
    with np.load(shapes) as f:P=f['P'];scale=f['state_scale']
    ellipse=read(ROOT/'terminal_invariant/ellipsoid_certificate.json')
    cert=read(ROOT/'interval_transition/finite_coverage.json')
    ext=read(ROOT/'interval_transition/inflight.json')
    assert cert['state_hash']==sha(ROOT/'interval_transition/finite_states.npz') and ext['extra_npz_sha256']==sha(ROOT/'interval_transition/inflight_extra.npz')
    with np.load(ROOT/'interval_transition/finite_states.npz') as f:xs=f['frozen'];rows_r=f['references']
    with np.load(ROOT/'interval_transition/inflight_extra.npz') as f:xs=np.concatenate([xs,f['destination'][:,None,:]],axis=1)
    assert xs.shape==(247,248,24) and np.array_equal(P,P.T) and np.all(scale>0)
    centers=np.tile(np.array([*eq['q8'],*([0.]*16)]),(247,1))
    centers[:,0]=rows_r[:,0]
    # Use all products with their actual signs and preserve cross terms in z^T P z.
    diff=xs-centers[:,None,:]
    zlo=down(down(diff)/scale)
    zhi=up(up(diff)/scale)
    bounds=(np.zeros(diff.shape[:-1]),np.zeros(diff.shape[:-1]))
    for i in range(24):
        x=(zlo[...,i],zhi[...,i])
        for j in range(i+1):
            y=(zlo[...,j],zhi[...,j])
            entry=(P[i,j] if i==j else 2*P[i,j]);assert np.isfinite(entry)
            v=prod(x,y)
            term=(down(entry*v[0]),up(entry*v[1])) if entry>=0 else (down(entry*v[1]),up(entry*v[0]))
            bounds=add(bounds,term)
    R=ellipse['ellipsoid_radius']
    inside=bounds[1]<=down(R*R)
    outside=bounds[0]>up(R*R)
    assert np.all(inside|outside) and not np.any(inside&outside)
    assert np.all(inside[:,-1])
    # From some index onward all remaining finite proof samples lie inside.
    # This statement is about suffixes of this finite graph only.
    suffix=np.logical_and.accumulate(inside[:,::-1],axis=1)[:,::-1]
    first=np.argmax(inside,axis=1);last_entry=np.argmax(suffix,axis=1)
    out=[]
    for i in range(247):
        out.append(dict(last_reference_row=i,first_finite_boundary_inside=int(first[i]),
            first_boundary_whose_remaining_measured_math_suffix_is_inside=int(last_entry[i]),last_examined_frozen_edge=247,
            terminal_fraction_of_radius_upper=float(up(np.sqrt(max(0.,bounds[1][i,-1]))/R)),
            infinite_invariance=None,all_settled_physical=None))
    rows('terminal_invariant/finite_membership_by_reference.csv',out)
    np.savez_compressed(ROOT/'terminal_invariant/finite_membership.npz',quadratic_form_lower=bounds[0],quadratic_form_upper=bounds[1],
                        contained=inside,first_entry=first,first_final_suffix=last_entry)
    result=dict(concrete_source_sha256=cert['state_hash'],inflight_source_sha256=ext['extra_npz_sha256'],shape_sha256=sha(shapes),
        equilibrium_reference='for frozen index j move only q1 centre to r1[j]; other q8 frozen and v8,warm8 at zero',geometry_binding=ids(eq),
        unique_final_references=247,timing_histories=493,held_boundaries_each=248,number_of_tested_points=inside.size,
        inside_at_freeze=int(inside[:,0].sum()),inside_at_last_boundary=int(inside[:,-1].sum()),inside_through_whole_finite_window=int(np.all(inside,axis=1).sum()),
        latest_first_entry_relative_steps=int(max(first)),latest_final_suffix_entry_relative_steps=int(max(last_entry)),
        latest_final_suffix_entry_nominal_sim_s=int(max(last_entry))*.002,largest_endpoint_norm_over_R_upper=float(up(np.sqrt(bounds[1][:,-1].max())/R)),
        earliest_finite_exit_downstream_of_a_previous_entry=bool(np.any(inside[:,:-1]&outside[:,1:])),
        proof_method='outward binary64 products/sums for verified P and represented z=(x-xc)/scale; strict comparison with outward R^2; includes original 246 frozen edges and one inflight allowance',
        post_247_edge_behavior=None,containment_of_Fh_for_all_Xhold=None,actual_SETTLED_or_HOLD_time=None,physical_trials=0,integration_count=0)
    save('terminal_invariant/finite_entry_certificate.json',result)
    print(result)

if __name__=='__main__':main()
