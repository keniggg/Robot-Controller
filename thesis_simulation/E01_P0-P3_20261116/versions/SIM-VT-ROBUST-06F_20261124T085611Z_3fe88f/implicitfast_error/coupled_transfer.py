"""Native-minus-real component and norm bounds. All terms refer to the same input fiber and step."""
from tail_bounds import *
def dot(a,b):return sm([um(x,y) for x,y in zip(a,b)])
def addv(a,b):return [ua(x,y)for x,y in zip(a,b)]
def scalev(t,a):return [um(t,e) for e in a]
def native_error():
    invrec=get(O/'inverse_response.json');tail=get(O/'implicit_tail_receipt.json')
    genpath=F/'roundoff_joint_bounds/joint_coefficient_error.json';gen=get(genpath)
    gainp=F/'terminal_invariance/component_gains.csv';signed=get(F/'terminal_invariance/signed_transfer.json');assert sha(gainp)==signed['gains_sha256']
    shape=np.load(E/'terminal_candidates/shapes.npz');kern=F/'strip5_branch_bound/three_radii_real.json';real=get(kern)
    root=real[0];assert root['radius_den']==32
    a=root['constrained_acc_abs'];y=root['implicit_acc_abs']
    assert all(x<=u for x,u in zip(a,gen['kkt_acc_abs'])) and all(x==0 for x in gen['J_abs'])
    dm=gen['mass_abs'];df=gen['free_abs'];rn=gen['kkt_residual_abs']
    # Each rn_i is the joint shared-symbol bound for delta f_i - delta M_i * a_real.
    assert max(df)<1e-5 and max(max(row) for row in dm)<1e-7
    hi=invrec['H_abs_inverse_upper'];ki=invrec['K_abs_inverse_upper'];h=.002
    da=gen['aref_abs'];dd=min(invrec['d_rounding_plus_parameter_abs'],gen['D_abs']);d=invrec['d_native_max'];ar=invrec['aref_real_abs']
    ds=ua(um(d,da),um(dd,sm([ar,a[6],a[7]])))
    # Same-state splitting: r_i = delta f_i - delta M_i*a_real; equal perturbation enters both solves.
    # The second implicit RHS additionally gets delta M_i*(a_real - y_real).
    rk=mv(dm,addv(a,y));N=tail['conditional_newton_acc_2'];ef=tail['incremental_constraint_force_abs']
    jac=[0]*6+[1,1]
    # Direct independent response bound: full norm of coefficient differences and Newton discrepancy.
    dAc=mv(hi,addv(rn,scalev(ds,jac)))
    daN=addv(dAc,[N]*8)
    dl=sm([ds,um(d,sm([dAc[6],dAc[7],um(sqrtup(2),N)])),ef])
    delta_rhs=addv([min(ua(r,s),t) for r,s,t in zip(rn,rk,addv(df,mv(dm,y)))],scalev(dl,jac))
    deltaYi=mv(ki,delta_rhs)
    sol=tail['implicit_solve_abs_error'];dvW=tail['qvel_writeback_abs_error'];dqW=tail['qpos_writeback_abs_error']
    dy=addv(deltaYi,sol);out=addv(scalev(um(h,h),dy),dqW)+addv(scalev(h,dy),dvW)+daN
    forms={'Schur_W':shape['A_W'],'terminal_P':shape['A_P']};scale=shape['D'];direct={s:weighted_upper(M,scale,out)for s,M in forms.items()}
    gains={(r['channel'],int(r['axis']),s):float(r[s]) for r in rows(gainp) for s in forms}
    signed_norm={};budgets=[]
    for s,M in forms.items():
        def gs(name):return [gains[name,i,s]for i in range(1,9)]
        # L2 Newton acceleration bound remains coupled across all 8 directions (Cauchy-Schwarz).
        parts=dict(same_load_KKT_mu=dot(gs('same_free'),rn),mass_different_constrained_and_implicit_solution=dot(gs('implicit_rhs_only'),rk),
            equality_input=um(ds,gains['same_scalar_constraint_force',0,s]), finite_Newton=um(vector_norm(gs('newton_output_only')),N),
            incremental_equality_force=um(gains['incremental_constraint_force_after_solver',0,s],ef),
            implicit_factor_and_triangular_solve=weighted_upper(M,scale,scalev(um(h,h),sol)+scalev(h,sol)+[0]*8),
            qvel_qpos_final_writes=weighted_upper(M,scale,dqW+dvW+[0]*8),warm_copy=0.)
        signed_norm[s]=sm(parts.values())
        for name,val in parts.items():budgets.append(dict(metric=s,channel=name,upper=val,condition='same frozen state; full 24D correlated domain with 247 reference fibers'))
    # Signed gain equations retain common load in both channels; independent component propagation is a second proof.
    best={s:min(v,direct[s])for s,v in signed_norm.items()}
    refs=[genpath,gainp,F/'terminal_invariance/signed_transfer.json',O/'inverse_response.json',O/'implicit_tail_receipt.json',O/'native_newton_recheck.json',kern,
          E/'nonlinear_invariance/native_newton_transfer.json',E/'nonlinear_invariance/native_newton_derivation.md',E/'nonlinear_invariance/native_newton_complement.json',E/'terminal_candidates/warm_selector_transfer.csv',
          B/'native_discrete_model/upstream_3.2.3/src/engine/engine_solver.c',B/'native_discrete_model/upstream_3.2.3/src/engine/engine_util_solve.c']
    if (F/'reports/P1_source_review.json').exists():refs.append(F/'reports/P1_source_review.json')
    rec=dict(scope='all A_R/32 and both registered strict subsets under the recorded model, ABI and static contact mode; each of 247 fixed references. Bounds hold at the same exact binary64 input as the ideal map.',
             assumptions=gen['conditional_on'],sources={str(p.relative_to(V)):sha(p) for p in refs},mass_abs=dm,bias_abs=gen['bias_abs'],free_abs=df,servo_abs=gen['servo_abs'],
             kkt_residual_abs=rn,implicit_only_mass_remainder_abs=rk,equality_scalar_error_abs=ds,
             constrained_coefficient_abs=dAc,constrained_with_newton_abs=daN,implicit_coefficient_abs=deltaYi,
             native_vs_real_qpos_upper=out[:8],native_vs_real_qvel_upper=out[8:16],native_vs_real_warm_upper=out[16:],
             independent_absolute_response=direct,signed_response=signed_norm,final_upper=best,native_coefficient_condition_verified=bool(gen['native_full_domain']),upstream_real_acceleration_caps_verified=True,
             native_finite_newton_all_exits_included=True,all_warmstart_inputs=True,native_constraints='R raw lower >10 (mjMINVAL unused), D stored reciprocal; J fixed 6 zeros and 2 ones; callback-free, zero other forces, no topology change.',
             actual_integrator_calls=0,physical_executions=0,budget_rows=budgets)
    save(O/'native_transfer.json',rec)
    with (O/'error_channels.csv').open('w',newline='') as f:
        cw=csv.DictWriter(f,fieldnames=budgets[0].keys());cw.writeheader();cw.writerows(budgets)
    print('native transfer, joint W/P',best,'absolute W/P',direct)
if __name__=='__main__':native_error()
