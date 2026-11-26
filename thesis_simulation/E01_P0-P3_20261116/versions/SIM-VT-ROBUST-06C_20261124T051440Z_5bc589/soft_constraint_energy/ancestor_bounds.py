"""Final directed kinetic, soft-storage and defect enclosures, including the extra in-flight edge."""
from moving_body_bounds import *

def ancestor_gram(model,geom):
    rat=lambda x:Fraction(float(x))
    norm=lambda x:sum(abs(rat(y)) for y in x)
    joints={int(b):j for j,b in enumerate(model.jnt_bodyid)}
    assert all(model.dof_armature==0) and all(model.jnt_pos.ravel()==0)
    shapes=[]
    for b in range(1,model.nbody):
        levers=[Fraction(0)]*8
        hinges=[False]*6
        length=norm(model.body_ipos[b]);par=b
        while par:
            j=joints.get(par)
            if j is not None:
                if j<6:
                    levers[j]=length
                    hinges[j]=True
                else:
                    levers[j]=Fraction(1)
                    length+=max(abs(rat(geom['lower'][j])),abs(rat(geom['upper'][j])))
            length+=norm(model.body_pos[par])
            par=int(model.body_parentid[par])
        shapes.append(dict(body=model.body(b).name,mass=float(model.body_mass[b]),max_inertia=float(max(model.body_inertia[b])),
               com_jacobian_norm_upper=[upper_fraction(x) for x in levers],hinge_is_ancestor=hinges,
               stationary_world_weld=not any(levers)))
    return shapes

def kinetic(v,shapes):
    out=np.zeros(v.shape[:-1])
    for b in shapes:
        if b['stationary_world_weld']:continue
        s=total(times(np.abs(v),np.asarray(b['com_jacobian_norm_upper'])))
        w=total(times(np.abs(v[...,:6]),np.asarray(b['hinge_is_ancestor'])))
        out=plus(out,plus(times(b['mass'],times(s,s)),times(b['max_inertia'],times(w,w))))
    return times(.5,out)

def main():
    eq,path=design();e=energy_functions()
    with np.load(path) as f:r=f['ref']
    geom=read(ROOT/'geometry_binding/local_safe_domain.json')
    coarse=read(ROOT/'soft_constraint_energy/moving_body_graph_certificate.json')
    base=read(ROOT/'soft_constraint_energy/energy_budget.json')
    storage=read(sealed(B,'soft_constraint_energy/whole_domain_storage.json'))
    # S(y,e) is defined from the Gram kinetic norm and fixed equality Jacobian.
    # A world yaw rotates all translational/angular columns and inertia tensors
    # together; it leaves every Gram product, A and S invariant at fixed e,y[1:].
    old_geom=read(sealed(A,'local_safe_domain/local_safe_domain.json'))
    assert geom['lower']==old_geom['lower'] and geom['upper']==old_geom['upper']
    H,(mass,imax,L)=coefficients(e.m,geom)
    assert e.np.all(e.m.jnt_axis[0]==[0,0,1]) and e.np.all(e.m.body_quat[e.m.jnt_bodyid[0]]==[1,0,0,0])
    factor=Fraction(1)/(Fraction(16,1000)+Fraction(1,10**16))**2
    gS=np.array([upper_fraction(Fraction(x)*factor) for x in storage['uniform_mass_sensitivity']['abs_dS_dy_upper']]);gS[0]=0.
    alpha=np.array([max(abs(a),abs(b)) for a,b in base['potential_gradient_at_design_SI']])
    args=(np.array(eq['q8']),e.m.actuator_gainprm[:,0],r[0],r,H,None,L,mass,imax,alpha,storage['k_position_N_m'][1],gS,None)
    shapes=ancestor_gram(e.m,geom)
    gst=ROOT/'interval_transition/finite_states.npz';extra=ROOT/'interval_transition/inflight_extra.npz'
    assert read(ROOT/'interval_transition/finite_coverage.json')['state_hash']==sha(gst)
    assert read(ROOT/'interval_transition/inflight.json')['extra_npz_sha256']==sha(extra)
    with np.load(gst,allow_pickle=False) as f:normals,holds=f['normal'],f['frozen']
    with np.load(extra,allow_pickle=False) as f:xprev,xend=f['source'],f['destination']
    assert np.array_equal(xprev,holds[:,-1])
    def edges(x,y,idx):
        quick=incremental(x,y,idx,args)
        dP,dS=quick[...,3],quick[...,4]
        k0,k1=kinetic(x[...,8:16],shapes),kinetic(y[...,8:16],shapes)
        abs_VS=plus(dP,dS)
        return np.stack([-plus(abs_VS,k0),plus(abs_VS,k1),k1,dP,dS],axis=-1)
    norm=edges(normals[:-1],normals[1:],np.arange(246))
    held=np.stack([edges(h[:-1],h[1:],np.full(246,i)) for i,h in enumerate(holds)])
    beyond=edges(xprev,xend,np.arange(247))
    assert len(norm)+held.shape[0]*held.shape[1]+len(beyond)==61255
    cumul=lambda arr:np.array([0.,*accumulate(arr,lambda s,x:float(plus(s,x)))])
    normtotal=cumul(norm[:,1]);holdtotal=np.stack([cumul(h[:,1]) for h in held])
    without=plus(normtotal,holdtotal[:,-1]);with_extra=plus(without,beyond[:,1])
    j0=int(np.argmax(without));j=int(np.argmax(with_extra))
    assert with_extra[j]<coarse['finite_horizon_largest_sum_positive_defect_upper_J']
    table=[]
    for i in range(247):
        table.append(dict(last_reference_index=i,math_run_edges=i,math_frozen_edges=246,extra_if_inflight=1,
          positive_defect_run_upper_J=normtotal[i],freeze_window_upper_J=holdtotal[i,-1],extra_edge_upper_J=beyond[i,1],
          total_without_extra_J=without[i],total_with_extra_J=with_extra[i],qualified_hold_end_sim_s=None))
    rows('soft_constraint_energy/final_defect_by_prefix.csv',table)
    store=ROOT/'soft_constraint_energy/final_edge_bounds.npz'
    np.savez_compressed(store,normal=norm,frozen=held,extra=beyond,
        columns=np.asarray(['defect_lower_J','defect_upper_J','kinetic_upper_J','abs_delta_gravity_spring_upper_J','abs_delta_soft_upper_J']),
        cumulative_positive_normal_J=normtotal,cumulative_positive_frozen_J=holdtotal)
    di=dict(identities=ids(eq),state_graph_sha256=sha(gst),inflight_extension_sha256=sha(extra),bound_stream_sha256=sha(store),
       algorithm='Each COM linear speed <= sum of absolute actual ancestor speeds times upper corresponding COM Jacobian column norm. Each rotating body angular speed uses its own ancestors only. Compiled joints have no armature. World-welded bodies contribute exactly zero. All component addition/multiplication rounds upward. Gravity and soft potential increments are bounded along the straight coordinate segment; position region is convex. W_reference within a fixed-reference edge is zero. J1 yaw derivative of analytic S is zero by Gram-product invariance. Per-reference jumps counted separately.',
       bound_type='analytic functional on every concrete native binary64 endpoint; multiplicity 493 timing labels, merging identical reference histories',
       body_jacobian_bounds=shapes,zero_yaw_derivative_of_position_storage=True,
       common_run_edges=246,short_frozen_edges=60762,extra_edges=247,total_proved_finite_edges=61255,freeze_math_window_s=.492,with_inflight_math_window_s=.494,
       largest_positive_edge_upper_J=float(max(norm[:,1].max(),held[:,:,1].max(),beyond[:,1].max())),
       max_kinetic_upper_J=float(max(norm[:,2].max(),held[:,:,2].max(),beyond[:,2].max())),
       cumulative_positive_without_extra_upper_J=float(without[j0]),maximizing_upper_without_extra_row=j0,
       cumulative_positive_including_extra_upper_J=float(with_extra[j]),maximizing_upper_including_extra_row=j,
       largest_extra_single_edge_upper_J=float(beyond[:,1].max()),
       conditional_energy_budget_J=base['conditional_remaining_positive_defect_budget_J'],
       remaining_after_finite_bounds_J=float(np.nextafter(base['conditional_remaining_positive_defect_budget_J']-with_extra[j],-np.inf)),
       worst_measured_prefix=None,whole_stop_and_physical_hold_sum_upper_J=None,qualified_finite_settling_upper_s=None,
       model_source_sha256=eq['model_sha256'],domain_sha256=sha(ROOT/'geometry_binding/local_safe_domain.json'),
       previously_tested_upper_bounds_J=[read(ROOT/'soft_constraint_energy/finite_graph_certificate.json')['finite_horizon_largest_sum_positive_defect_upper_J'],
                                   coarse['finite_horizon_largest_sum_positive_defect_upper_J']],
       scope='fixed documented deterministic lineage only, maximum of upper bounds and no generic velocity or capture guarantee',
       native_steps=0,new_forward_calls=0)
    save('soft_constraint_energy/final_energy_certificate.json',di)
    for k in ('max_kinetic_upper_J','largest_positive_edge_upper_J','cumulative_positive_without_extra_upper_J','maximizing_upper_without_extra_row','cumulative_positive_including_extra_upper_J','maximizing_upper_including_extra_row','largest_extra_single_edge_upper_J','remaining_after_finite_bounds_J'):
        print(k,di[k])
if __name__=='__main__':main()
