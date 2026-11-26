"""Check independent frozen-reference equilibria and a directed counterexample to a rectangular terminal set."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'soft_constraint_energy'))
from shared import *

def main():
    import numpy as np
    b,path=design()
    e=energy_functions()
    m,mj=e.m,e.mj
    with np.load(path,allow_pickle=False) as f:r=f['ref'];t=f['t_s']
    assert np.all(r[:,1:]==r[0,1:]) and np.array_equal(b['reference_q8'],r[0])
    sealed(B,'interval_transition/first_boundary.py')
    sys.path.insert(0,str(B/'interval_transition'))
    import first_boundary as interval
    owner_path=sealed(PREP,'source/stop_owner.py')
    assert all(getattr(mj,'get_mjcb_'+k)() is None for k in ('control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter'))
    mhalf=np.asarray(b['q8'])
    actual=np.asarray(read(ROOT/'geometry_binding/local_safe_domain.json')['lower'])
    upper=np.asarray(read(ROOT/'geometry_binding/local_safe_domain.json')['upper'])
    amp=max(abs(r[:,0]-r[0,0]))
    vmax=max(abs(np.diff(r[:,0])/np.diff(t)))
    assert amp>0 and vmax>0
    # The synthetic candidate uses the actual J1 travel amplitude for its position width and
    # the nominal peak reference speed for a test velocity. Neither is a physical settling limit.
    centers=[];numeric={}
    for row,ref in enumerate(r):
        value=float(ref[0])
        if value not in numeric:
            q=mhalf.copy();q[0]=value
            d=mj.MjData(m)
            d.qpos[:]=q;d.ctrl[:]=ref
            mj.mj_forward(m,d)
            assert d.time==0 and d.ncon==0 and d.nefc==1 and all(d.eq_active)
            residual=d.qfrc_smooth+d.qfrc_constraint
            assert np.all(d.qpos==q) and not np.any(d.qvel) and np.all(q>actual) and np.all(q<upper)
            numeric[value]=dict(analytic_yaw_shift_rad=value-r[0,0],max_abs_generalized_force_residual_mixed_SI=float(max(abs(residual))),
                    max_arm_qacc_rad_s2=float(max(abs(d.qacc[:6]))),max_finger_qacc_m_s2=float(max(abs(d.qacc[6:]))),
                    max_con_lambda_diff_from_first_N=abs(float(d.efc_force[0])-float(b['data']['constraint_force_N'])) if 'constraint_force_N' in b['data'] else None,
                    ncon=d.ncon,nefc=d.nefc,e_m=float(d.efc_pos[0]))
        centers.append(dict(last_reference_row=row,**numeric[value]))
    rows('terminal_invariant/reference_equilibria.csv',centers)
    d=mj.MjData(m);d.qpos[:]=mhalf;d.qpos[0]=float(mhalf[0]+amp);d.qvel[0]=vmax;d.ctrl[:]=r[0]
    q0=d.qpos.copy();v0=d.qvel.copy()
    mj.mj_forward(m,d)
    assert d.ncon==0 and d.nefc==1 and np.all(d.qpos==q0) and np.all(d.qvel==v0)
    adr=list(map(int,m.dof_Madr));pid=list(map(int,m.dof_parentid))
    derivative=np.zeros(m.nM);derivative[adr]=m.actuator_biasprm[:,2];h=float(m.opt.timestep)
    def pt(x):return interval.pt(float(x))
    lhs=[interval.madd(pt(x),pt(-h),pt(z)) for x,z in zip(d.qM,derivative)]
    rhs=[interval.add(pt(x),pt(y)) for x,y in zip(d.qfrc_smooth,d.qfrc_constraint)]
    acc,_=interval.factor_solve(lhs,rhs,adr,pid)
    v1=[interval.madd(pt(x),pt(h),a) for x,a in zip(v0,acc)]
    q1=[interval.madd(pt(x),pt(h),v) for x,v in zip(q0,v1)]
    # Use the actually encoded upper-face coordinate and a rectilinear set, not the ideal sum C+width with decimal rounding.
    assert q1[0][0]>q0[0] and all(lo<band[0]<=band[1]<hi for lo,band,hi in zip(actual,q1,upper))
    excess=interval.add(q1[0],(-q0[0],-q0[0]))
    result=dict(identities=ids(b),numeric_distinct_reference_centers=len(numeric),reference_rows=len(centers),
       variation='Joint1 is a vertical base yaw. In exact rigid arithmetic gravity, M at fixed body coordinates, spring extension and equality are invariant under equal translation of q1,r1. Each prefix equilibrium therefore has q1=r1; equality, gravity and other servo balances are shared.',
       static_checks_are_finite=True,max_generalized_force_residual=max(z['max_abs_generalized_force_residual_mixed_SI'] for z in centers),
       physical_stop_policy_bound=False,test_box='Positions: J1 [center-amplitude,encoded upper edge]; other positions center +/-0.01 of distance to nearest actual domain face. Velocities include both zero and [v_ref_peak,0,...]. STOP is latched, CTRL=r0, warmstart=0, equality active. Additional admissible warmstart widths do not remove this counterexample.',
       test_velocity_source='max(abs(diff(J1 ref)/diff(t_s)))',reference_peak_velocity_rad_s=float(vmax),reference_amplitude_rad=float(amp),
       encoded_q0=q0.tolist(),encoded_v0=v0.tolist(),warmstart_input=[0.]*8,reference=r[0].tolist(),
       source='one fresh mj_forward for this independent test state, exact binary64 frozen coefficients + verified outward sparse LDL in detached intervals',
       qM=d.qM.tolist(),qfrc_smooth=d.qfrc_smooth.tolist(),qfrc_constraint=d.qfrc_constraint.tolist(),constrained_qacc=d.qacc.tolist(),
       mass_addresses=adr,mass_parents=pid,velocity_derivative_diag=m.actuator_biasprm[:,2].tolist(),
       candidate_box_upper_q1_rad=float(q0[0]),next_velocity_enclosure=v1,next_position_enclosure=q1,
       outward_on_J1_rad=list(excess),box_invariant=False,inside_frozen_geometric_domain_input_and_output=True,
       reachable_from_design='UNKNOWN',carton_contact=0,no_applied_external_force=True,
       scope='constructive refutation of this specific axis-aligned candidate using one included point; other terminal sets remain open',
       solver_WARMSTART='zero at independent probe, finite original native solver in mj_forward',step_integrations=0,physical_trials=0,
       static_forward_calls=len(numeric)+1,model=m.opt.timestep,proof_source_sha256=sha(B/'interval_transition/first_boundary.py'))
    save('terminal_invariant/rectangle_counterexample.json',result)
    print('TERMINAL',len(numeric),result['max_generalized_force_residual'],excess)
if __name__=='__main__':
    main()
