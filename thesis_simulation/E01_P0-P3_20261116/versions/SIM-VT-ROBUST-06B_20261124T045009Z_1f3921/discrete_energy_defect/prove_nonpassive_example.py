"""A single mathematical counterexample to unconditional discrete passivity on the whole box.
This independent point is not claimed reachable from the frozen bench initial state.
"""
from prove_first_energy import (ROOT,HERE,PRE,iv,read,sha,energy,exact,enclose,dot,box,
                                qref,local,s,m,np,json)
from pathlib import Path

def ld_solve(M,b):
    """Dense real LDL factor/solve with positive interval pivot certificates."""
    n=len(b)
    L=[[exact(int(i==j)) for j in range(n)] for i in range(n)]
    piv=[]
    for k in range(n):
        dk=M[k][k]-sum(L[k][j]**2*piv[j] for j in range(k))
        assert float(dk.a)>0
        piv.append(dk)
        for i in range(k+1,n):
            L[i][k]=(M[i][k]-sum(L[i][j]*piv[j]*L[k][j] for j in range(k)))/dk
    work=[]
    for i in range(n):
        work.append(b[i]-sum(L[i][j]*work[j] for j in range(i)))
    x=[work[i]/piv[i] for i in range(n)]
    for i in reversed(range(n)):
        x[i]-=sum(L[j][i]*x[j] for j in range(i+1,n))
    return x

def main():
    diagnostics=read(HERE/'isolated_map_diagnostics.json')
    witness=next(row for row in diagnostics['records'] if row['input']=='scaled_low e 0.0 slider_speed 0.05')
    q=witness['q8'];v=witness['v8']
    assert q[6]+q[7]==0 and all(x==0 for x in v[:6])
    assert all(lo<=val<=hi for (lo,hi),val in zip(local['actual_q8_bounds'],q))
    # Velocity basis yields COM translation/angular Jacobian columns directly in SI.
    col=[energy(dict(q=q,v=[int(i==j) for i in range(8)]),components=True) for j in range(8)]
    M=[[sum(a[0]*dot(a[2],b[2])+sum(I*w*ww for I,w,ww in zip(a[1],a[3],b[3]))
            for a,b in zip(col[i],col[j])) for j in range(8)] for i in range(8)]
    grav=[exact(x) for x in m.opt.gravity]
    # All hinge rates are zero; at constant slider velocity all COM trajectories
    # have zero Cartesian acceleration for qdd=0, and every angular velocity is zero.
    # Thus RNE bias has only gravity at this exact starting point.
    g=[-sum(b[0]*dot(b[2],grav) for b in axis) for axis in col]
    qp=[exact(x) for x in q]; vp=[exact(x) for x in v]
    K=[exact(x) for x in m.actuator_gainprm[:,0]]
    damp=[exact(-x) for x in m.actuator_biasprm[:,2]]
    tor=[k*(r-x)-b*vel for k,r,x,b,vel in zip(K,qref,qp,damp,vp)]
    assert all(float(f.a)>low and float(f.b)<hi for f,(low,hi) in zip(tor,m.actuator_forcerange))
    free=[t-y for t,y in zip(tor,g)]
    J=[exact(int(i>=6)) for i in range(8)]
    z=ld_solve(M,J);A=dot(J,z);assert float(A.a)>s['inverse_effective_mass_per_kg'][0]
    h=exact(m.opt.timestep);tc=exact(m.eq_solref[0,0]);dmax=exact(m.eq_solimp[0,1])
    d0=exact(m.eq_solimp[0,0]);w=sum(exact(x) for x in m.dof_invweight0[6:])
    R=w*(1-d0)/d0
    aref=-2/(dmax*tc)*dot(J,vp)
    lamb=(aref-dot(z,free))/(A+R)
    # Vector of bounded numerical residual in RHS would be an additional term.
    # Bracket both zero scalar error and a hypothetical 1 microN additive solver error.
    cases=[]
    for slack_N in [0.,.000001]:
        lam=lamb+iv.mpf([exact(-slack_N).a,exact(slack_N).b])
        rhs=[x+j*lam for x,j in zip(free,J)]
        H=[[M[i][j]+(h*damp[i] if i==j else exact(0)) for j in range(8)] for i in range(8)]
        acc=ld_solve(H,rhs)
        v1=[b+h*a for b,a in zip(vp,acc)]
        q1=[x+h*b for x,b in zip(qp,v1)]
        assert all(float(x.a)>lo and float(x.b)<hi for x,(lo,hi) in zip(q1,local['actual_q8_bounds']))
        E=energy(dict(q=qp,v=vp));E1=energy(dict(q=q1,v=v1))
        delta={k:E1[k]-E[k] for k in E};total=sum(delta.values())
        assert float(total.a)>0.000069 and E['soft_position'].a==0
        cases.append(dict(extra_assumed_lambda_interval_halfwidth_N=slack_N,interval_total_defect_J=enclose(total),
                          interval_delta_J={k:enclose(x) for k,x in delta.items()},first_image_e_m=enclose(q1[6]+q1[7]),
                          both_input_and_output_inside_geometric_box=True))
    out=dict(status='PASS_COUNTEREXAMPLE_EXACT_REAL_EQUATIONS_ONLY',claim_refuted='Every state in the geometric box dissipates extended mechanical energy at a fixed reference after one original-form implicitfast update in exact arithmetic.',
             frozen_model_sha256=s['model_sha256'],frozen_reference_sha256=s['path_sha256'],joint_positions=q,joint_velocities=v,
             physically_reachable_from_frozen_initial='UNKNOWN',independent_physical_trial_count=0,new_native_integrations=0,
             input_basis='Directed interval rigid FK and COM Jacobians, Gram mass, gravity virtual work, scalar soft equality and exact implicitfast linear solve. State chosen by prior static diagnostic.',
             source_state_id='mathematical_counterexample_only',reference_work_J=0,external_work_J=0,mpmath_iv_decimal_digits=iv.dps,
             A_per_kg=enclose(A),lambda_mathematical_N=enclose(lamb),cases=cases,
             limits='No claim of actual binary64 state lineage or nonlinear solver residual enclosure at this hypothetical point; the 1 microN tolerance exercise shows sensitivity only.',
             evidence={str(x.relative_to(ROOT)):sha(x) for x in [HERE/'prove_first_energy.py',HERE/'isolated_map_diagnostics.json',ROOT/'soft_constraint_energy/whole_domain_storage.json']})
    (HERE/'nonpassive_mathematical_witness.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print(out['cases'][0]['interval_total_defect_J'])
if __name__=='__main__':main()
