"""Directed component bounds on changes of true stored energy on the finite native proof graph.
No simulator state is created. Binary64 values in the archived graph are the inputs.
"""
import sys
from fractions import Fraction
from itertools import accumulate
import numpy as np
from shared import *

# Each upper operation on nonnegative bounds is rounded toward positive infinity.
def up(a):return np.nextafter(a,np.inf)
def plus(a,b):return up(a+b)
def times(a,b):return up(a*b)
def total(a,axis=-1):
    ax=np.moveaxis(a,axis,-1)
    s=np.zeros(ax.shape[:-1])
    for i in range(ax.shape[-1]):s=plus(s,ax[...,i])
    return s

def absdiff(a,b):return up(abs(a-b))
def upper_fraction(x):
    v=float(x)
    return float(np.nextafter(v,np.inf)) if Fraction(v)<x else v

def coefficients(model,geom):
    # Replace Euclidean lever lengths by their exact 1-norm upper bounds.
    rat=lambda x:Fraction(float(x))
    norm1=lambda a:sum(abs(rat(x)) for x in a)
    C=[[Fraction(0) for j in range(8)] for i in range(8)]
    gmag=norm1(model.opt.gravity)
    j_for_b={int(b):i for i,b in enumerate(model.jnt_bodyid)}
    tm=Fraction(0);rotmass=Fraction(0);maxlever=Fraction(0)
    for b in range(1,model.nbody):
        if model.body_weldid[b]==0:continue  # Fixed workcell bodies have exactly zero Cartesian velocity.
        m=rat(model.body_mass[b]);tm+=m;rotmass+=max(rat(x) for x in model.body_inertia[b])
        a=b;chain=[]
        while a:
            chain.append(a);a=int(model.body_parentid[a])
        hinges=[];extent=Fraction(0)
        def addrot(length):
            for i in hinges:
                for j in hinges:C[i][j]+=m*gmag*length
        for a in reversed(chain):
            ell=norm1(model.body_pos[a]);extent+=ell;addrot(ell)
            if a in j_for_b:
                j=j_for_b[a]
                if j<6:hinges.append(j)
                else:
                    ext=max(abs(rat(geom['lower'][j])),abs(rat(geom['upper'][j])))
                    extent+=ext;addrot(ext)
                    for i in hinges:
                        C[i][j]+=m*gmag;C[j][i]+=m*gmag
        ext=norm1(model.body_ipos[b]);addrot(ext);maxlever=max(maxlever,extent+ext)
    C[0]=[Fraction(0)]*8
    for row in C:row[0]=Fraction(0)
    return np.array([[upper_fraction(x) for x in row] for row in C]),[upper_fraction(x) for x in (tm,rotmass,maxlever)]

def incremental(x,y,idx,params):
    q0,v0=x[...,:8],x[...,8:16]
    q1,v1=y[...,:8],y[...,8:16]
    qstar,K,r0,refs,H,mu,L,mass,imax,alpha,ks,gS,pmax = params
    dx=absdiff(q1,q0)
    # 1st-order gravity at the proven centre; spring is affine in q.
    # This absolute bound also covers both signs of each physical change.
    motion=plus(absdiff(q0,qstar),times(.5,dx))
    dgrad=np.stack([total(times(H[i],motion)) for i in range(8)],axis=-1)
    # alpha is absolute upper bound at qstar and r0.
    spring_delta=times(K,plus(motion,absdiff(refs[idx],r0)))
    Vbound=total(times(dx,plus(plus(alpha,dgrad),spring_delta)))
    # The energy is evaluated at one frozen r inside each edge. Instantaneous
    # changes of r on the boundary enter the separate per-prefix jump-work table.
    def kin(v):
        w=total(abs(v[...,:6]));s=total(abs(v[...,6:]))
        a=plus(times(L,w),s)
        return times(.5,plus(times(mass,times(a,a)),times(imax,times(w,w))))
    T0,T1=kin(v0),kin(v1)
    # S(y,e) has dS/de=k(y,e)e. Use the actual transition in e rather than
    # subtracting two unrelated coarse bounds on absolute storage. For y, the
    # frozen global derivative is proportional to e^2. Scale from its proved
    # upper bound with the maximum endpoint |e| on the interpolation segment.
    el0=plus(abs((q0[...,6]+q0[...,7])),0.)
    el1=plus(abs((q1[...,6]+q1[...,7])),0.)
    E=np.maximum(el0,el1)
    # All sampled fingers have opposite signs; Sterbenz guarantees exact slide
    # sums on this near-symmetric geometry; this check is valid per exposure.
    assert np.all(q0[...,6]<0) and np.all(q1[...,6]<0)
    for q in (q0,q1):
        assert np.all(-q[...,6]<=2*q[...,7]) and np.all(q[...,7]<=-2*q[...,6])
    de=absdiff(q1[...,6]+q1[...,7],q0[...,6]+q0[...,7])
    dy=np.concatenate([dx[...,:6],times(.5,plus(dx[...,6],dx[...,7]))[...,None]],axis=-1)
    dSe=times(times(ks,E),de)
    dSy=times(times(E,E),total(times(gS,dy)))
    Sbound=plus(dSe,dSy)
    upper=plus(plus(Vbound,Sbound),T1)
    lower=-plus(plus(Vbound,Sbound),T0)
    # Static cross work within an edge need not be sign definite. Endpoint
    # energy with actual v and frozen r already accounts for its net effect.
    return np.stack([lower,upper,T1,Vbound,Sbound],axis=-1)

def main():
    eq,path=design()
    e=energy_functions()
    with np.load(path) as f:ref=f['ref']
    geom=read(ROOT/'geometry_binding/local_safe_domain.json')
    oldstor=read(sealed(B,'soft_constraint_energy/whole_domain_storage.json'))
    budget=read(ROOT/'soft_constraint_energy/energy_budget.json')
    assert eq['model_sha256']==budget['binding']['model_sha256']==oldstor['model_sha256']
    dom=read(sealed(A,'local_safe_domain/local_safe_domain.json'))
    assert np.array_equal(geom['lower'],dom['lower']) and np.array_equal(geom['upper'],dom['upper'])
    H,(mass,imax,L)=coefficients(e.m,geom)
    k=float(oldstor['k_position_N_m'][1])
    inv=oldstor['uniform_mass_sensitivity']
    # The predecessor derivation used exactly maxe=0.016+1e-16 metres; its JSON
    # scalar 'max_abs_e_m' was rounded upwards and must not be used as divisor.
    invscale=Fraction(1)/(Fraction(16,1000)+Fraction(1,10**16))**2
    gS=np.array([upper_fraction(Fraction(x)*invscale) for x in inv['abs_dS_dy_upper']])
    alpha=np.array([max(abs(a),abs(b)) for a,b in budget['potential_gradient_at_design_SI']])
    args=(np.array(eq['q8']),e.m.actuator_gainprm[:,0],ref[0],ref,H,None,L,mass,imax,alpha,k,gS,None)
    fpath=ROOT/'interval_transition/finite_states.npz'
    with np.load(fpath,allow_pickle=False) as f:
        normal=f['normal'];held=f['frozen']
    assert normal.shape==(247,24) and held.shape[:2]==(247,247) and held.shape[-1]==24
    check=read(ROOT/"interval_transition/finite_coverage.json")
    assert check["state_hash"]==sha(fpath) and check["new_source_state_sha256"]==eq["state_vector_sha256"]
    assert np.array_equal(normal,held[:,0,:]) and np.isfinite(normal).all() and np.isfinite(held).all()
    # Each edge k -> k+1 uses row k, including k=0. Verify first
    # branching point against stored independent short certificates.
    short=read(ROOT/'interval_transition/new_edges.json')
    for edge in short['steps']:
        ix=edge['source_sim_step'];use_row=edge['reference_rows'][-1]
        if use_row==ix:
            assert np.array_equal(normal[ix+1,:8],edge['q1'])
        else:
            assert np.array_equal(held[use_row,ix+1-use_row,:8],edge['q1'])
    nedge=incremental(normal[:-1],normal[1:],np.arange(246),args)
    blocks=[]
    for i in range(247):
        blocks.append(incremental(held[i,:-1],held[i,1:],np.full(246,i,dtype=int),args))
    hedges=np.stack(blocks)
    assert nedge.shape==(246,5) and hedges.shape==(247,246,5)
    assert np.isfinite(nedge).all() and np.isfinite(hedges).all()
    assert np.all(nedge[:,0]<=0) and np.all(hedges[:,:,1]>=0)
    cumul=lambda v:np.array([0.,*accumulate(v,lambda s,z: float(plus(s,z)))])
    normal_total=cumul(nedge[:,1])
    # accumulate() initializes from the first element itself (already outward).
    freeze_total=np.stack([cumul(block[:,1]) for block in hedges])
    full=plus(normal_total,freeze_total[:,-1])
    fmax=int(np.argmax(full))
    np.savez_compressed(ROOT/'soft_constraint_energy/moving_body_edge_bounds.npz',normal_bounds=nedge,frozen_bounds=hedges,
        columns=np.asarray(['defect_lower_J','defect_upper_J','kinetic_upper_J','abs_delta_gravity_spring_upper_J','abs_delta_soft_upper_J']),
        cumulative_positive_normal_J=normal_total,cumulative_positive_frozen_J=freeze_total)
    rows('soft_constraint_energy/moving_body_defect_by_prefix.csv',[dict(last_reference_row=i,run_edges=i,freeze_edges=246,
        nominal_positive_defect_upper_J=normal_total[i],fixed_reference_positive_defect_upper_J=freeze_total[i,-1],
        combined_positive_defect_upper_J=full[i],bound_including_all_legal_reference_work_and_recenter_J=plus(full[i],budget['every_prefix_reference_and_recenter_upper_J']),
        conditional_energy_margin_remaining_J=float(np.nextafter(budget['conditional_remaining_positive_defect_budget_J']-full[i],-np.inf)),
        evidence='exact frozen deterministic numerical lineage; finite mathematical diagnostic horizon') for i in range(247)])
    check=float(np.max(np.maximum(nedge[:,2].max(),hedges[:,:,2].max())))
    cert=dict(identities=ids(eq),finite_graph_sha256=sha(fpath),energy_budget_sha256=sha(ROOT/'soft_constraint_energy/energy_budget.json'),
        interval_AR_source_sha256=sha(B/'soft_constraint_energy/bound_storage.py'),bounds_array_sha256=sha(ROOT/'soft_constraint_energy/moving_body_edge_bounds.npz'),
        reference_rows=247,requests=247,timing_choices=493,dated_edges_normal=246,frozen_rows=247,frozen_edges_per_row=246,
        finite_freeze_duration_sim_s=.492,local_analytic_storage_global_J=budget['domain_position_storage_strict_upper_J'],
        full_graph_max_kinetic_upper_J=check,largest_single_positive_defect_upper_J=float(max(nedge[:,1].max(),hedges[:,:,1].max())),
        finite_horizon_largest_sum_positive_defect_upper_J=float(full[fmax]),maximizing_certified_upper_row=fmax,
        worst_actual_energy_prefix='unknown; maximizer is of the conservative bound',conditional_remaining_after_worst_finite_bound_J=float(np.nextafter(budget['conditional_remaining_positive_defect_budget_J']-full[fmax],-np.inf)),
        outside_after_qualified_hold_cumulative_upper_J=None,qualified_finite_stop_or_hold_time_s=None,
        proof='v-based global rigid kinetic bound; directional gravity Hessian majorant + exact affine servo potential around equilibrium; soft storage e and y derivative bounds; every binary64 abs, multiply and add rounded outward; per-edge stored energy evaluated at fixed r; boundary changes of reference are independently charged',
        scope='only registered deterministic binary, state, schedule, edges and fixed diagnostic duration. No terminal invariance or unlimited-time implication.',
        gravity_hessian_abs_majorant=H.tolist(),total_moving_mass_bound=mass,sum_max_principal_inertia_bound=imax,maximum_lever_m=L,mj_steps=0,new_static_forwards=0)
    save('soft_constraint_energy/moving_body_graph_certificate.json',cert)
    print('FINITE',cert['finite_horizon_largest_sum_positive_defect_upper_J'],fmax,check,cert['largest_single_positive_defect_upper_J'])

if __name__=='__main__':main()
