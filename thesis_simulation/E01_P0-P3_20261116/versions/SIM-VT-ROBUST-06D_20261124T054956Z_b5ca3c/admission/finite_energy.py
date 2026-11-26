"""Extend the frozen per-edge energy enclosure on the unchanged mathematical bench."""
import sys
from pathlib import Path
import numpy as np
from fractions import Fraction
from itertools import accumulate
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import ROOT, get, verified, sha, put, table

def run():
    sources={n:verified('C','soft_constraint_energy/'+n) for n in ['moving_body_bounds.py','ancestor_bounds.py','shared.py','energy_budget.json','moving_body_graph_certificate.json','final_energy_certificate.json','final_edge_bounds.npz']}
    sys.path.insert(0,str(sources['ancestor_bounds.py'].parent))
    from ancestor_bounds import incremental, kinetic, plus, upper_fraction
    e=get(sources['energy_budget.json']);c=get(sources['moving_body_graph_certificate.json']);a=get(sources['final_energy_certificate.json'])
    s=get(verified('B','soft_constraint_energy/whole_domain_storage.json'))
    b=get(verified('C','equilibrium/bound_candidate.json'));dom=get(verified('C','geometry_binding/local_safe_domain.json'))
    graph_path=ROOT/'nonlinear_invariance/extended_graph.npz'
    with np.load(graph_path) as f:xs=f['states'];enc=f['enclosures']
    with np.load(verified('C','interval_transition/inflight_extra.npz')) as f:end=f['destination'];origin=f['source']
    assert xs.shape==(247,201,24) and xs[:,0].tobytes()==end.tobytes()
    assert np.isfinite(xs).all() and np.all(xs[:,:,:8]>=dom['lower']) and np.all(xs[:,:,:8]<=dom['upper'])
    assert np.all(enc[...,0]>=dom['lower']) and np.all(enc[...,1]<=dom['upper'])
    with np.load(verified('C','equilibrium_search/bench_path.npz')) as f:refs=f['ref']
    fac=Fraction(1)/(Fraction(16,1000)+Fraction(1,10**16))**2
    grad=np.array([upper_fraction(Fraction(float(v))*fac) for v in s['uniform_mass_sensitivity']['abs_dS_dy_upper']])
    grad[0]=0.
    args=(np.array(b['q8']),np.array(b['kp']),refs[0],refs,np.array(c['gravity_hessian_abs_majorant']),None,c['maximum_lever_m'],c['total_moving_mass_bound'],c['sum_max_principal_inertia_bound'],
          np.max(np.abs(e['potential_gradient_at_design_SI']),axis=1),s['k_position_N_m'][1],grad,None)
    def upper(x,y,idx):
        quick=incremental(x,y,idx,args)
        return plus(plus(quick[...,3],quick[...,4]),kinetic(y[...,8:16],a['body_jacobian_bounds']))
    with np.load(sources['final_edge_bounds.npz']) as f:
        assert np.array_equal(upper(origin,end,np.arange(247)),f['extra'][:,1])
        normal=f['cumulative_positive_normal_J'];held=f['cumulative_positive_frozen_J'];extra=f['extra'][:,1]
    fresh=np.stack([upper(x[:-1],x[1:],np.full(200,i)) for i,x in enumerate(xs)])
    assert np.all(np.isfinite(fresh)) and np.all(fresh>=0)
    by_row=[]
    for i,(n,h,last,extension) in enumerate(zip(normal,held,extra,fresh)):
        base=plus(n,h)
        tail=[*accumulate(extension,lambda x,y:float(plus(x,y)),initial=float(plus(base[-1],last)))]
        by_row.append(np.r_[base,tail])
    full=np.array(by_row)
    assert full.shape==(247,448) and np.all(np.diff(full,axis=1)>=0)
    assert full[:,247].max()==a['cumulative_positive_including_extra_upper_J']
    out=ROOT/'admission/finite_energy_bounds.npz'
    assert not out.exists()
    np.savez_compressed(out,extension_upper_J=fresh,cumulative_upper_J=full)
    table('admission/finite_energy_by_row.csv',[dict(last_reference_row=i,edge247_closure_J=x[247],edge447_closure_J=x[-1]) for i,x in enumerate(full)])
    cert=dict(scope='fixed binary and initial state; directional bounds for concrete trajectories, at most 447 frozen-reference edges after final index; positive increments, reference jumps separately budgeted',parent_edges=a['total_proved_finite_edges'],
          new_edges=int(fresh.size),total_primary_and_extended_math_edges=int(fresh.size)+a['total_proved_finite_edges'],
          source_state_sha256=b['state_vector_sha256'],path_sha256=b['path_sha256'],parent_energy_J=float(full[:,247].max()),
          extended_energy_J=float(full[:,-1].max()),largest_bound_row=int(np.argmax(full[:,-1])),
          remaining_conditional_J=float(np.nextafter(a['conditional_energy_budget_J']-full[:,-1].max(),-np.inf)),
          numeric_sources={p.name:sha(p) for p in [*sources.values(),graph_path,out]},physical_steps=0,static_forwards=0,
          bound_to_indefinite_horizon=None)
    put('admission/finite_energy_certificate.json',cert)
    return cert
if __name__=='__main__':print(run())
