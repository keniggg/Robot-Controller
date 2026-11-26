"""Nonintegrating binary64 error proof for sparse factorization, back substitution and public writes."""
from pathlib import Path
import csv,hashlib,json
from math_bounds import *
O=Path(__file__).resolve().parent;F=O.parent;V=F.parent
E=V/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678'
D=V/'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c'
B=V/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def get(p):return json.loads(p.read_text())
def rows(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def save(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
def ancestry(par,k):
    i=par[k]
    while i>=0:
        yield i
        i=par[i]
def bound():
    model=E/'nonlinear_invariance/compiled.json';shape=E/'terminal_candidates/shapes.npz';coef=E/'terminal_candidates/warm_model_coefficients.csv'
    subs=E/'terminal_candidates/component_support.csv';err=D/'admission/equality_submap_certificate.json'
    nc=E/'nonlinear_invariance/native_newton_transfer.json';co=E/'nonlinear_invariance/native_newton_complement.json'
    eng=B/'native_discrete_model/upstream_3.2.3/src/engine'
    newton=O/'native_newton_recheck.json';joint=F/'roundoff_joint_bounds/joint_coefficient_error.json'
    tracked=[model,shape,coef,subs,err,nc,co,newton,joint]+[eng/s for s in ['engine_forward.c','engine_core_constraint.c','engine_core_smooth.c','engine_derivative.c','engine_support.c']]
    abi_path=F/'crb_analysis/model_abi.json';abi=get(abi_path);tracked.append(abi_path)
    assert abi['dof_simplenum']==[0]*8 and abi['dof_damping']==[0]*8 and abi['dof_armature']==[0]*8
    assert abi['qpos0']==[0]*8 and abi['actuator_dyntype']==[0]*8 and abi['nplugin']==0
    sources={str(p.relative_to(V)):sha(p) for p in tracked}
    c=get(model);f=np.load(shape);n=get(newton);e=get(co);p1=get(joint);eq=dict(regularizer=p1['R_abs'],reference_acceleration_m_s2=p1['aref_abs']);h=c['timestep'];par=c['parent'];kd=c['damps']
    assert h==.002 and par==[-1,0,1,2,3,4,5,5] and kd==[12,12,12,10,10,7,7,7]
    x={(r['quantity'],int(r['i']),int(r['j'])):(float(r['lower']),float(r['upper']))for r in rows(coef)}
    sub={r['observable']:float(r['radius_upper'])for r in rows(subs) if r['form']=='A'}
    m=[[expand(x['M',i,j],1e-7) for j in range(8)]for i in range(8)]
    M=[[Pair(a) for a in row] for row in m]
    free=[expand(x['free',i,0],1e-5) for i in range(8)]
    ar=expand(x['aref',0,0],eq['reference_acceleration_m_s2']);rr=x['R',0,0];rrn=expand(rr,eq['regularizer'])
    d=inv(rrn);deltad=ua(up(eq['regularizer']/dn(rrn[0]*rr[0])),rounderr(d[1]));d=expand(d,rounderr(d[1]))
    force_e=max(n['computed_constraint_force_incremental_error'],e['incremental_scalar_constraint_force_roundoff_upper'])
    lambdamax=ua(um(d[1],ua(mag(ar),um(sqrtup(2),ua(n['stationary_acc_2_upper'],n['terminal_worst_acceleration_l2_error'])))),force_e)
    jn=Pair((-lambdamax,lambdamax));rhs=[Pair(z)+(jn if i>=6 else Pair(0)) for i,z in enumerate(free)]
    H=[[add(m[i][j],d) if min(i,j)>=6 else m[i][j] for j in range(8)] for i in range(8)]
    K=[[add(m[i][j],mul(iv(h),iv(kd[i]))) if i==j else m[i][j] for j in range(8)]for i in range(8)]
    hi,gH=matrix_abs_inverse(H);ki,gK=matrix_abs_inverse(K)
    save(O/'inverse_response.json',dict(H_abs_inverse_upper=hi,K_abs_inverse_upper=ki,inf_residual_H=gH,inf_residual_K=gK,d_native_max=d[1],d_rounding_plus_parameter_abs=deltad,aref_roundoff_abs=eq['reference_acceleration_m_s2'],aref_real_abs=mag(x['aref',0,0]),sources=sources,conditional_native_M_entry=1e-7))
    LD=[r[:] for r in M]
    for i in range(8):
        LD[i][i]=M[i][i]+Pair(h)*Pair(kd[i])
    piv=[]
    for k in reversed(range(8)):
        lo=dn(LD[k][k].x[0]-LD[k][k].e);assert lo>1e-15;piv.append([k,lo])
        for i in ancestry(par,k):
            tmp=LD[k][i]/LD[k][k]
            for j in [i,*ancestry(par,i)]:
                LD[i][j]=LD[i][j]-tmp*LD[k][j]
            LD[k][i]=tmp
    diag=[Pair(1)/LD[i][i] for i in range(8)]
    sol=rhs[:]
    for i in reversed(range(8)):
        for j in ancestry(par,i):sol[j]=sol[j]-LD[i][j]*sol[i]
    sol=[s*dj for s,dj in zip(sol,diag)]
    for i in range(8):
        for j in ancestry(par,i):sol[i]=sol[i]-LD[i][j]*sol[j]
    # Native-to-exact error at fixed inputs; all solver and K formation rounding is counted here.
    solve_e=[s.e for s in sol];vround=[];qround=[]
    for i in range(8):
        center=(min(f['refs'][:,0]),max(f['refs'][:,0])) if i==0 else iv(f['center'][i])
        q=Pair(expand(center,up(sub['q'+str(i)]/32)));v=Pair(expand(iv(0.),up(sub['v'+str(i)]/32)))
        ya=Pair(expand(sol[i].x,sol[i].e))
        newv=v+Pair(h)*ya;newq=q+Pair(h)*newv
        qround.append(newq.e);vround.append(newv.e)
    save(O/'implicit_tail_receipt.json',dict(integrations=0,native_calls=0,scope='All native operations in the implicitfast tail at one fixed binary64 input; A_R/32 and nested sets, 247 frozen yaw references; upstream stored-coefficient hypotheses explicitly separate.',conditions=['box for native mass within 1e-7 per entry and free force within 1e-5 per entry of frozen real model','binary64 nearest finite results, original non-simple DOFs and original coefficients, sole equality as archived','original no fluid, tendon or passive damping; analytical velocity derivative diagonal of negative actuator damping'],source_anchors={'K formation, factor, solve, state update':'engine_forward.c:935-996','packed factor and positive pivots':'engine_core_smooth.c:1315-1380','ordered sparse solve':'engine_core_smooth.c:1393-1444','q/v update and warm copy':'engine_forward.c:711,726-752; engine_support.c:1507-1528','known zeros':'branches x[i]==0 omit exact zero products; all 8 joints are scalar, no quaternion qpos writes'},sources=sources,positive_pivots_lower=piv,qacc_binary_output_abs=[ua(mag(s.x),s.e) for s in sol],implicit_solve_abs_error=solve_e,qvel_writeback_abs_error=vround,qpos_writeback_abs_error=qround,warm_copy_abs_error=[0]*8,force_abs_upper=lambdamax,conditional_newton_acc_2=n['terminal_worst_acceleration_l2_error'],incremental_constraint_force_abs=force_e,stages=['native qM and full smooth+constraint RHS','MhB assembly: M+h*diag(kd)','reverse sparse LDL and inverse pivots','backward unit triangular solve, diagonal scale, forward solve','velocity writeback, then scalar hinge/slide position writeback with new velocity','warm copies converged Newton acceleration before implicit factorization']))
    print(gH,gK,min(x[1] for x in piv),max(solve_e),max(vround),max(qround))
if __name__=='__main__':bound()
