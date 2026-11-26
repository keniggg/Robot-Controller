"""Recenter the frozen eight-axis energy bound, preserving the soft equality and original servos."""
from fractions import Fraction
from shared import A, B, ROOT, design, energy_functions, ids, read, rows, save, sealed, sha


def main():
    e = energy_functions()
    n, iv, exact, enclose, m = e.np, e.iv, e.exact, e.enclose, e.m
    b, trajectory = design()
    with n.load(trajectory,allow_pickle=False) as ar:
        ref = ar['ref'].copy()
    assert len(ref)==247 and n.all(ref[:,1:]==ref[0,1:])
    q = b['q8']
    r = b['reference_q8']
    assert n.array_equal(ref[0],r)
    e.qref[:]=[exact(x) for x in r]
    geometry_path = ROOT/'geometry_binding/local_safe_domain.json'
    geo=read(geometry_path)
    domain=list(zip(geo['lower'],geo['upper']))
    old_geom=read(sealed(A,'local_safe_domain/local_safe_domain.json'))
    assert n.array_equal(geo['lower'],old_geom['lower']) and n.array_equal(geo['upper'],old_geom['upper'])
    assert all(lo < x < hi for (lo,hi),x in zip(domain,q))
    storage=read(sealed(B,'soft_constraint_energy/whole_domain_storage.json'))
    assert storage['model_sha256']==b['model_sha256']
    grav = [exact(x) for x in m.opt.gravity]
    g=[]
    for i in range(8):
        bodies=e.energy(dict(q=q,v=[int(j==i) for j in range(8)]),components=True)
        g.append(-sum(mass*e.dot(vel,grav) for mass,_,vel,_ in bodies))
    K=[exact(x) for x in m.actuator_gainprm[:,0]]
    C=[[exact(0) for _ in range(8)] for _ in range(8)]
    gravnorm=iv.sqrt(e.dot(grav,grav))
    revolute_to_body={int(y):i for i,y in enumerate(m.jnt_bodyid)}
    def norm(x):return iv.sqrt(sum(exact(v)**2 for v in x))
    for i in range(1,m.nbody):
        scale=exact(m.body_mass[i])*gravnorm
        chain=[]
        j=i
        while j:
            chain.append(j)
            j=int(m.body_parentid[j])
        hinges=[]
        def addrot(length):
            for u in hinges:
                for v in hinges:
                    C[u][v]+=scale*length
        for body in reversed(chain):
            addrot(norm(m.body_pos[body]))
            if body in revolute_to_body:
                j=revolute_to_body[body]
                if j<6:
                    hinges.append(j)
                else:
                    addrot(exact(max(abs(x) for x in domain[j])))
                    for u in hinges:
                        C[u][j]+=scale
                        C[j][u]+=scale
        addrot(norm(m.body_ipos[i]))
    assert n.array_equal(m.jnt_axis[0],[0,0,1]) and n.array_equal(m.body_quat[m.jnt_bodyid[0]],[1,0,0,0]) and m.opt.gravity[0]==m.opt.gravity[1]==0
    C[0]=[exact(0) for _ in range(8)]
    for row in C:row[0]=exact(0)
    scaled=[sum(C[i][j]/iv.sqrt(K[i]*K[j]) for j in range(8)) for i in range(8)]
    beta=exact(1)-exact(max(enclose(v)[1] for v in scaled))
    assert float(beta.a)>0
    alpha=[g[i]+K[i]*(exact(q[i])-exact(r[i])) for i in range(8)]
    energy_offset=sum(x**2/(2*beta*k) for x,k in zip(alpha,K))
    center=[-x/(beta*k) for x,k in zip(alpha,K)]
    kval=[exact(x) for x in storage['k_position_N_m']]
    eps=exact(q[6])+exact(q[7])
    S0=iv.mpf([kval[0].a,kval[1].b])*eps**2/2
    # P(q)-P(q0) >= beta/2 sum K_i (delta q_i - center_i)^2 - energy_offset.
    # T and absolute S are nonnegative on every pre-exit state; S0 must be charged.
    barriers=[]
    for i, (lo,hi) in enumerate(domain):
        for face in (lo,hi):
            x=exact(face)-exact(q[i])
            V=beta*K[i]*(x-center[i])**2/2-energy_offset-S0
            barriers.append(dict(axis=i,face=face,face_lower_J=enclose(V)[0]))
    width=max(abs(Fraction(x)-Fraction(q[0])) for x in domain[0])
    assert r[0]==q[0],(r[0],q[0])
    j1=Fraction(float(m.actuator_gainprm[0,0]))
    rho=[Fraction(x)-Fraction(r[0]) for x in ref[:,0]]
    tv=Fraction(0);work=[]
    for i,x in enumerate(rho):
        if i:tv+=abs(x-rho[i-1])
        u=j1*width*(tv+abs(x))
        work.append(dict(accepted_index=i,variation_rad=float(tv),rho_rad=float(x),work_and_recenter_upper_J=enclose(exact(u))[1]))
    cap=min(row['face_lower_J'] for row in barriers)
    worst=max(row['work_and_recenter_upper_J'] for row in work)
    remainder=enclose(exact(cap)-exact(worst))[0]
    assert remainder>0
    # Position restoration dual norm bounds from the original source derive solely from
    # compiled slider directions, slide child masses, and the Link6 inertia in fixed body frames.
    # These coefficients do not require identical numerical old/new q box endpoints.
    maxe=max(abs(Fraction(domain[6][i])+Fraction(domain[7][i])) for i in (0,1))
    global_storage=enclose(kval[1]*exact(maxe)**2/2)[1]
    kin0=e.energy(dict(q=q,v=[0]*8))['kinetic']
    assert float(kin0.b)==0
    # Decompose the equality load using only zero-velocity native dynamics at this static state.
    # Position servo CTRL supplied to an isolated workspace, not transported to any actuator.
    d=e.mj.MjData(m)
    for name in ('control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter'):
        assert getattr(e.mj,'get_mjcb_'+name)() is None
    d.qpos[:]=q;d.ctrl[:]=r
    e.mj.mj_forward(m,d)
    assert d.ncon==0 and d.nefc==1 and d.time==0
    M=n.zeros((8,8));e.mj.mj_fullM(m,M,d.qM)
    J=n.asarray(d.efc_J[:8]);z=n.linalg.solve(M,J);Aeff=float(J@z)
    reg=float(d.efc_R[0]);den=Aeff+reg
    free=d.qfrc_smooth.copy()
    kb,db,imp,_=d.efc_KBIP[0]
    err=float(d.efc_pos[0]);de=float(J@d.qvel)
    pos=-float(kb*imp*err)/den
    damping=-float(db*de)/den
    grav_term=float(z@d.qfrc_bias)/den
    servo_term=-float(z@d.qfrc_actuator)/den
    cross=-float(z@free)/den
    force=pos+damping+cross
    native=float(d.efc_force[0])
    assert abs(force-native)<1e-10
    exchange=dict(residual_m=err,residual_velocity_m_s=de,effective_inverse_mass_per_kg=Aeff,R_per_kg=reg,
            k_position_N_m=float(kb*imp)/den,b_common_Ns_m=float(db)/den,position_lambda_N=pos,
            damping_lambda_N=damping,free_lambda_N=cross,free_gravity_bias_N=grav_term,free_servo_N=servo_term,
            free_J2_gravity_N=float(z[1]*d.qfrc_bias[1]/den),free_J3_gravity_N=float(z[2]*d.qfrc_bias[2]/den),
            scalar_analytic_N=force,native_solver_N=native,native_constraint_power_W=native*de,
            cross_power_W=cross*de,servo_power_W=float(d.qfrc_actuator@d.qvel),instantaneous_kinetic_J=0.0)
    rows('soft_constraint_energy/gravity_barriers.csv',barriers)
    rows('soft_constraint_energy/prefix_reference_work.csv',work)
    certificate=dict(schema='06C.energy/1',binding=ids(b),geometry_file=str(geometry_path.relative_to(ROOT)),
        geometry_sha256=sha(geometry_path),prior_storage_proof_sha256=sha(B/'soft_constraint_energy/bound_storage.py'),
        source_eq_sha256=sha(ROOT/'equilibrium/bound_candidate.json'),method='directed 70-digit intervals on gravity FK and Hessian, exact rational frozen reference changes',
        model_SI='hinge radians, sliders metres, all work joules',delta_e_scope='position part in exact scalar equality; finite Newton, roundoff and free-motion cross work separate',
        gravity_gradient_at_design_SI=[enclose(x) for x in g],potential_gradient_at_design_SI=[enclose(x) for x in alpha],
        scaled_gravity_curvature_beta_lower=enclose(beta)[0],gravity_square_completion_offset_upper_J=enclose(energy_offset)[1],
        stiffness_bounds_N_m=storage['k_position_N_m'],domain_abs_e_upper_m=enclose(exact(maxe))[1],
        domain_position_storage_strict_upper_J=global_storage,at_2p5mm_position_storage_J=enclose(iv.mpf([kval[0].a,kval[1].b])*exact(Fraction(25,10000))**2/2),
        equilibrium_storage_J=enclose(S0),equilibrium_load=exchange,unchanged_reference_after_freeze_work_J=0.,
        absolute_barrier_lower_including_S0_J=cap,minimizing_axis=min(barriers,key=lambda x:x['face_lower_J'])['axis'],
        every_prefix_reference_and_recenter_upper_J=worst,conditional_remaining_positive_defect_budget_J=remainder,
        equation='safe first-exit test requires all native positive defects (including solver errors and clamp effects) below the remaining budget, plus proof of the intermediate boundary domain; endpoint energy alone does not certify a jumping step',
        conditional_kinetic_upper_J_if_total_positive_defect_at_most_D='D + work_upper + square_completion_offset_upper + S0_upper; Q0 = candidate static state, V recentered at its reference',
        kinetic_upper_in_geometry_box_with_unrestricted_velocity_J=None,
        whole_stop_reachable_kinetic_upper_J=None,whole_horizon_positive_defect_upper_J=None,worst_complete_stop_prefix=None,
        frame='06C B: new state and compensated frozen reference, no instantaneous transfer from the original 06B state',
        native_static_forward_calls=1,physical_integrations=0,target_dispatches=0)
    save('soft_constraint_energy/energy_budget.json',certificate)
    print('BARRIER',cap,'WORK',worst,'REMAINING',remainder,'S0',enclose(S0),'LOAD',exchange)


if __name__=='__main__':
    main()
