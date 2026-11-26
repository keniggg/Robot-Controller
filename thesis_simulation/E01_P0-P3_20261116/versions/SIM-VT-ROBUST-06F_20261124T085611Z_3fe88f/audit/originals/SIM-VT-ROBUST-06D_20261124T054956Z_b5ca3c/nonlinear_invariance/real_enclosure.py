"""Eight common-mode intervals cover every quiet candidate input. Real mechanical solve only."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from common import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from static_map import np
B=sm.B
sys.path.insert(0,str(B/'discrete_energy_defect'))
from prove_first_energy import iv,energy,dot,scale,add,cross,mv,mm,quatR,jointR,exact,box,enclose,ID,ZERO,m
from prove_nonpassive_example import ld_solve
def ivbox(a,b):return iv.mpf([a.a,b.b])
def hb(radius):s=exact(radius);return ivbox(-s,s)
def basis(n):return [exact(float(x)) for x in n]
def real_matrices(q,v):
    cols=[energy(dict(q=q,v=[int(i==j) for i in range(8)]),components=True) for j in range(8)]
    M=[[sum(a[0]*dot(a[2],b[2])+sum(I*w*ww for I,w,ww in zip(a[1],a[3],b[3]))
            for a,b in zip(cols[i],cols[j])) for j in range(8)] for i in range(8)]
    frame={0:(ID,ZERO,ZERO,ZERO)};force=[];torque=[];grav=basis(m.opt.gravity)
    for j,b in enumerate(m.jnt_bodyid):
        Rp,wp,alp,ap=frame[m.body_parentid[b]];base=mm(Rp,quatR(basis(m.body_quat[b])))
        axis=basis(m.jnt_axis[j]);u=mv(base,axis);lever=mv(Rp,basis(m.body_pos[b]))
        if j<6:
            rb=mm(base,jointR(axis,q[j]));wb=add(wp,scale(v[j],u));ab=add(alp,scale(v[j],cross(wp,u)))
        else:
            rb=base;wb=wp;ab=alp;lever=add(lever,scale(q[j],u))
        ao=add(add(ap,cross(alp,lever)),cross(wp,cross(wp,lever)))
        if j>=6:ao=add(ao,scale(2*v[j],cross(wp,u)))
        frame[b]=(rb,wb,ab,ao)
        rc=mv(rb,basis(m.body_ipos[b]));ac=add(add(ao,cross(ab,rc)),cross(wb,cross(wb,rc)))
        force.append(scale(exact(m.body_mass[b]),add(ac,scale(-1,grav))))
        Rt=list(zip(*mm(rb,quatR(basis(m.body_iquat[b])))))
        al=mv(Rt,ab);om=mv(Rt,wb);I=basis(m.body_inertia[b])
        torque.append(add([i*a for i,a in zip(I,al)],cross(om,[i*w for i,w in zip(I,om)])))
    bias=[sum(dot(x[2],f)+dot(x[3],t) for x,f,t in zip(col,force,torque)) for col in cols]
    return M,bias

def main():
    eq=read(C/'equilibrium/bound_candidate.json');support={r['observable']:float(r['support_upper']) for r in rows(N/'all_axis_support.csv') if r['candidate']=='B_policy_scaled'}
    with np.load(N/'quiet_parameters.npz') as z:refs=z['refs'];scaleD=z['D'];As=z['A']*scaleD[None,:]/scaleD[:,None]
    xm=basis(eq['q8']);qdev=[hb(support['q'+str(i)]) for i in range(8)];v=[hb(support['v'+str(i)]) for i in range(8)];q=add(xm,qdev)
    q[0]=ivbox(exact(float(refs[:,0].min())),exact(float(refs[:,0].max())))+qdev[0]
    assert np.all(m.dof_damping==0) and np.all(m.dof_armature==0)
    M,bias=real_matrices(q,v)
    ref=basis(eq['reference_q8']);h=exact(float(m.opt.timestep));kp=basis(m.actuator_gainprm[:,0]);kd=basis(-m.actuator_biasprm[:,2])
    tau=[k*(r-x-d)-c*vv for k,r,x,d,c,vv in zip(kp,ref,xm,qdev,kd,v)]
    assert all(float(f.a)>l and float(f.b)<u for f,(l,u) in zip(tau,m.actuator_forcerange))
    free=[t-g for t,g in zip(tau,bias)];J=basis([0]*6+[1,1]);smooth=ld_solve(M,free);MJ=ld_solve(M,J);jia=dot(J,MJ)
    assert float(jia.a)>0
    H=[[M[i][j]+(h*kd[i] if i==j else 0) for j in range(8)] for i in range(8)]
    ic0,ic1,width,mid,power=basis(m.eq_solimp[0]);tc=exact(max(float(m.eq_solref[0,0]),2*float(h.a)))
    zr=exact(m.eq_solref[0,1]);K=1/(ic1*tc*zr)**2;Bv=2/(ic1*tc);wm=sum(basis(m.dof_invweight0[6:]))
    assert m.eq_solimp[0,3]==.5 and m.eq_solimp[0,4]==2
    # Symmetric envelope includes all actual coupling residuals, including both signs.
    center_e=xm[6]+xm[7];E=exact(support['equality_q']);jv=hb(2*support['common_v']);out=[]
    arm_whole=read(N/'schur_certificates.json')['result']['B_policy_scaled']
    with np.load(N/'quiet_parameters.npz') as z:W=z['B_policy_scaled_W'];A=z['A']
    unit_z=qdev+v+[hb(support['warm'+str(i)]) for i in range(8)]
    for k in range(8):
        e=ivbox(E*(-1+k/4),E*(-1+(k+1)/4))
        I=ic0+(ic1-ic0)*(e/width)**2/mid;R=(1-I)*wm/I
        aref=-Bv*jv-K*I*e
        lam=(aref-dot(J,smooth))/(R+jia)
        rhs=[g+j*lam for g,j in zip(free,J)];acc=ld_solve(H,rhs)
        w1=add(smooth,scale(lam,MJ))
        v1=add(v,scale(h,acc));d1=add(qdev,scale(h,v1))
        # Remainder of the true real-arithmetic operator relative to the stored finite-Jacobian A.
        residual=[]
        for i,z1 in enumerate(d1+v1+w1):
            residual.append((z1-sum(exact(float(a))*zz for a,zz in zip(A[i],unit_z)))/exact(float(scaleD[i])))
        cost=sum(exact(float(W[i,j]))*residual[i]*residual[j] for i in range(24) for j in range(24))
        out.append(dict(cell=k,e_lower_m=enclose(e)[0],e_upper_m=enclose(e)[1],lambda_lower_N=enclose(lam)[0],lambda_upper_N=enclose(lam)[1],
           true_schur_real_upper=enclose(cost)[1],sufficient_cap=arm_whole['global_schur_budget_lower'],
           enclosure_passes=bool(float(cost.b)<arm_whole['global_schur_budget_lower']),native_solver_rounding_enclosed=False))
    csvout(N/'global_real_cells.csv',out)
    dump(N/'global_real_enclosure.json',dict(status='PARTIAL_REAL_MAP_OUTER_BOUND_TOO_WIDE',domain='entire 24D policy ellipse projected to coordinate outer boxes, with all frozen yaw references and eight common-mode strips',
       model_sha256=eq['model_sha256'],full_domain_servo_range=[enclose(f) for f in tau],no_real_force_saturation=True,
       inverse_effective_mass=enclose(jia),M_diagonal_ranges=[enclose(M[j][j]) for j in range(8)],
       bias_ranges=[enclose(g) for g in bias],smooth_acceleration_ranges=[enclose(a) for a in smooth],
       native_solver_remainder=None,real_exact_schur_cell_count=8,resolved=sum(r['enclosure_passes'] for r in out),unresolved=sum(not r['enclosure_passes'] for r in out),
       maximum_real_outer_cost=max(r['true_schur_real_upper'] for r in out),method='70-digit interval FK/Gram, full RNE velocity products and gravity, real M/H interval LDL positivity, one exact scalar constraint minimizer, weighted quadratic form for all interval inputs. This wrapping upper is insufficient; it does not certify or disprove native invariance.',
       missing='Correlated interval slope for true mass/RNE/LDL and finite binary warmstart and Newton branching; measured point Hessians are diagnostic only.',
       physical_integrations=0))
if __name__=='__main__':main()
