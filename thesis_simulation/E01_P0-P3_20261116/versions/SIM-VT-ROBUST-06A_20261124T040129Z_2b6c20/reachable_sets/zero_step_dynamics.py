"""Static constrained inverse/forward dynamics, variational energy bounds; never integrates."""
import csv, hashlib, json, math, os, sys
from pathlib import Path
OUT=Path(__file__).resolve().parent
ROOT=OUT.parent
PREP=ROOT.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
LOCK=ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(name,x):
    (OUT/name).write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def csvout(name,rows):
    with (OUT/name).open('w',newline='',encoding='utf-8') as f:
        out=csv.DictWriter(f,fieldnames=list(rows[0]));out.writeheader();out.writerows(rows)
def static_analysis():
    locked=json.loads(LOCK.read_bytes())['inputs']
    for k in ('runtime_configuration','runtime___init__.py','runtime_libmujoco.so.3.2.3'):
        assert sha(Path(locked[k]['path']))==locked[k]['sha256']
    cfg=json.loads(Path(locked['runtime_configuration']['path']).read_bytes())
    sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
    import mujoco as mj
    import numpy as np
    from types import SimpleNamespace
    def forbidden(*a,**k):raise AssertionError('Integration/actuation/dispatch disabled')
    for name in ('mj_step','mj_step1','mj_step2','mj_Euler','mj_implicit','mj_RungeKutta','mj_integratePos','mj_setState','mj_forward','mj_fwdActuation'):
        if hasattr(mj,name):setattr(mj,name,forbidden)
    assert mj.__version__=='3.2.3' and all(getattr(mj,'get_mjcb_'+n)() is None for n in ['control','passive','act_dyn','act_gain','act_bias','contactfilter','sensor'])
    scpath=PREP/'models/stop_bench/scene_contract.json'
    scene=json.loads(scpath.read_bytes());xml=scpath.with_name('model.xml')
    assert sha(xml)==scene['model_sha256']
    m=mj.MjModel.from_xml_path(str(xml));d=mj.MjData(m)
    assert m.nq==m.nv==m.nu==8 and m.na==0 and m.nplugin==0
    assert list(m.jnt_qposadr)==list(m.jnt_dofadr)==list(m.actuator_trnid[:,0])==list(range(8))
    assert np.all(m.actuator_gear[:,0]==1) and np.all(m.actuator_gear[:,1:]==0)
    assert np.all(m.dof_damping==0) and np.all(m.jnt_stiffness==0)
    q=np.array(scene['bench_static_inspection_q8'])
    # Symmetric local state domain (absolute slider state differs from command saturation).
    width=np.array([.015]*6+[.0025]*2)
    kg=m.actuator_gainprm[:,0].copy();kd=-m.actuator_biasprm[:,2].copy()
    assert np.array_equal(kg,-m.actuator_biasprm[:,1]) and np.all(m.actuator_biasprm[:,0]==0)
    def place(x):
        d.qpos[:]=x
        mj.mj_kinematics(m,d)
        U=-np.sum(m.body_mass[:,None]*d.xipos*m.opt.gravity)
        return float(U)
    def statics(x):
        place(x)
        mj.mj_fwdPosition(m,d);mj.mj_fwdVelocity(m,d)
        return d.qfrc_bias.copy()
    g=statics(q)
    mass=np.zeros((8,8));mj.mj_fullM(m,mass,d.qM)
    assert np.max(np.abs(d.qfrc_actuator))==0 and np.max(np.abs(d.qvel))==0
    # At r=q,v=0 all eight position servos have exactly zero force. No ctrl is assigned.
    mj.mj_fwdAcceleration(m,d);mj.mj_fwdConstraint(m,d)
    acc=d.qacc.copy();freeacc=d.qacc_smooth.copy()
    con=dict(ncon=d.ncon,nefc=d.nefc,efc_type=d.efc_type[:d.nefc].tolist(),efc_J=d.efc_J[:8*d.nefc].reshape(-1,8).tolist(),efc_D=d.efc_D[:d.nefc].tolist(),efc_force=d.efc_force[:d.nefc].tolist(),qfrc_constraint=d.qfrc_constraint.tolist())
    assert d.ncon==0 and con['nefc']==1
    assert np.max(np.abs(mass@acc+d.qfrc_bias-d.qfrc_passive-d.qfrc_constraint))<1e-10
    bodies=[dict(name=m.body(i).name,parent=m.body(int(m.body_parentid[i])).name,mass_kg=float(m.body_mass[i]),inertia_principal_kg_m2=m.body_inertia[i].tolist(),body_offset=m.body_pos[i].tolist(),inertial_offset=m.body_ipos[i].tolist()) for i in range(m.nbody)]
    # Gravitational-potential Hessian: a rotated link offset contributes at most
    # |g| m |offset| to every pair of ancestor angle derivatives, including repeated axes.
    # Differentiating a translating slider once instead contributes |g| m per ancestor angle.
    C=np.zeros((8,8));grav=float(np.linalg.norm(m.opt.gravity))
    joints={int(b):i for i,b in enumerate(m.jnt_bodyid)}
    for body in range(1,m.nbody):
        body_mass=m.body_mass[body]
        if not body_mass:continue
        chain=[];i=body
        while i:
            chain.append(i);i=int(m.body_parentid[i])
        revolute=[]
        for b in reversed(chain):
            idx=np.ix_(revolute,revolute)
            C[idx]+=body_mass*grav*np.linalg.norm(m.body_pos[b])
            if b not in joints:continue
            j=joints[b]
            if j<6:
                revolute.append(j)
            else:
                C[idx]+=body_mass*grav*(abs(q[j])+width[j])
                for a in revolute:
                    C[a,j]+=body_mass*grav;C[j,a]+=body_mass*grav
        C[np.ix_(revolute,revolute)]+=body_mass*grav*np.linalg.norm(m.body_ipos[body])
    C[0,:]=0;C[:,0]=0  # Joint1 rotates exactly about world z, parallel to gravity.
    assert np.array_equal(m.jnt_axis[0],[0,0,1]) and np.all(m.body_quat[1]==[1,0,0,0]) and m.opt.gravity[0]==m.opt.gravity[1]==0
    # Gershgorin is used only after scaling by stiffness. Row sum gives a readily audited upper bound.
    Babs=C/np.sqrt(kg[:,None]*kg)
    beta=1-float(np.max(Babs.sum(axis=1)))
    assert beta>0
    offset=-g/(beta*kg)
    energy_offset=float(np.dot(g*g,1/kg)/(2*beta))
    bounds=np.abs(offset)+np.sqrt(2*energy_offset/(beta*kg))
    E0=place(q)
    def E(x):
        delta=x-q
        return place(x)-E0+float(.5*np.sum(kg*delta**2))
    tests=[]
    for overlap,resvel in [(0.,0.),(.00010,-.00010),(.00030,-.00010)]:
        test_q=q.copy();test_q[6:]+=overlap
        d.qvel[:]=0.;d.qvel[6:]=resvel
        bias=statics(test_q)
        M=np.empty((8,8));mj.mj_fullM(m,M,d.qM)
        j=d.efc_J[:8].copy()
        spring=-kg*(test_q-q)
        tau=np.clip(spring-kd*d.qvel,m.actuator_forcerange[:,0],m.actuator_forcerange[:,1])
        a0=np.linalg.solve(M,tau+d.qfrc_passive-bias)
        R=float(d.efc_R[0])
        lam=(d.efc_aref[0]-float(j@a0))/(float(j@np.linalg.solve(M,j))+R)
        compare_a0=np.linalg.solve(M,d.qfrc_passive-bias)
        compare_lam=(d.efc_aref[0]-float(j@compare_a0))/(float(j@np.linalg.solve(M,j))+R)
        mj.mj_fwdAcceleration(m,d);mj.mj_fwdConstraint(m,d)
        residual_lam=float(compare_lam-d.efc_force[0]);assert abs(residual_lam)<1e-8
        cp=float(lam*(j@d.qvel)); dp=float((tau-spring)@d.qvel)
        tests.append(dict(slider_residual_m=float(j@test_q),slider_residual_speed_m_s=float(j@d.qvel),
                    equality_multiplier_N=float(lam),native_comparison_zero_applied_force_residual_N=residual_lam,regularizer=R,servo_dissipation_W=dp,constraint_power_W=cp,
                    spring_gravity_kinetic_energy_rate_W=dp+cp,point_source='algebraic single equality; no integration'))
    assert abs(tests[0]['equality_multiplier_N']-con['efc_force'][0])<1e-9
    assert any(x['spring_gravity_kinetic_energy_rate_W']>0 for x in tests)
    csvout('soft_constraint_power_witness.csv',tests)
    d.qvel[:]=0.
    hist=ROOT.parent/'SIM-VT-ROBUST-05_20261123T073404Z_744712/raw_index/OBSPOSE03_SETTLE.npz'
    assert sha(hist)+'  raw_index/OBSPOSE03_SETTLE.npz' in (hist.parents[1]/'SHA256SUMS').read_text().splitlines()
    with np.load(hist,allow_pickle=False) as tr:
        assert np.array_equal(tr['ctrl'],np.tile(q,(len(tr['ctrl']),1)))
        qh,vh=tr['q_actual'][-1].copy(),tr['v_actual'][-1].copy()
        step=int(tr['source_step'][-1]); group=str(tr['source_group_id'].item())
    statics(qh);M=np.empty((8,8));mj.mj_fullM(m,M,d.qM)
    Kh=float(vh@M@vh/2);Eh=E(qh)
    save('alternative_historical_state.json',dict(path=str(hist),sha256=sha(hist),source_step=step,source_group_id=group,
        q8=qh.tolist(),dq8=vh.tolist(),reference_q8=q.tolist(),historical_scene='carton with separate dynamic body and support',
        gravity_plus_servo_energy_relative_to_reference_J=Eh,kinetic_energy_recomputed_bench_J=Kh,
        total_reduced_energy_relative_to_reference_J=Eh+Kh,soft_mimic_residual_m=float(qh[6]+qh[7]),
        import_performed=False,zero_velocity_at_archived_endpoint=bool(np.all(vh==0)),
        limitations='Previous physical source state; trace and prospective bench have different complete states and scene identities. Supplying measured q,dq to the ideal model does not establish a start-state receipt or a bound on discrete energy injection.'))
    # Equality storage slice. Separate pure position restoring multiplier from
    # free-acceleration coupling. This is a static integral over geometry, not time.
    stor=[]
    for sign in (-1,1):
        egrid=np.linspace(0.,.016,257)*sign
        restore=[];free=[]
        for e in egrid:
            x=q.copy();x[6:]+=e/2
            bias=statics(x)
            M=np.empty((8,8));mj.mj_fullM(m,M,d.qM)
            J=d.efc_J[:8].copy()
            den=float(J@np.linalg.solve(M,J))+float(d.efc_R[0])
            lam_K=float(d.efc_aref[0])/den
            lam_other=-float(J@np.linalg.solve(M, -kg*(x-q)-bias))/den
            restore.append(lam_K);free.append(lam_other)
        for i in range(0,len(egrid),2):
            def work(stride):
                return float(-np.trapz(np.array(restore[:i+1:stride]),egrid[:i+1:stride]))
            stor.append(dict(path='q_arm=q_ref and opposed opening fixed; common residual displaced statically',signed_residual_m=egrid[i],
                lambda_position_N=restore[i],lambda_free_accel_coupling_N=free[i],position_storage_slice_J=work(1),
                quad_2h_vs_h_abs_diff_J=abs(work(2)-work(1)),quadrature_step_m=abs(egrid[1]-egrid[0])))
    csvout('soft_storage_slice.csv',stor)
    # Independent check of zero-speed gravity gradient.
    steps=np.array([1e-6]*6+[1e-7]*2)
    gfd=np.array([(place(q+np.eye(8)[j]*steps[j])-place(q-np.eye(8)[j]*steps[j]))/(2*steps[j]) for j in range(8)])
    assert np.max(abs(gfd-g))<1e-7
    def make(x):return np.r_[x[:6],q[6]+x[6],q[7]-x[6]]
    def f(x):return E(make(x))
    def df(x):
        qi=make(x)
        total=statics(qi)+kg*(qi-q)
        return np.r_[total[:6],total[6]-total[7]]
    feasible=list(zip(q[:6]-width[:6],q[:6]+width[:6]))+[(-width[6],width[6])]
    x0=np.r_[q[:6],0.]
    def optimize(box):
        lo,hi=np.array(box).T
        x=np.clip(x0.copy(),lo,hi)
        stiffness=np.r_[kg[:6],kg[6]+kg[7]]
        for _ in range(400):
            y=np.clip(x-df(x)/stiffness,lo,hi)
            if max(abs(y-x))<1e-14:return SimpleNamespace(success=True),make(y)
            x=y
        return SimpleNamespace(success=False),make(x)
    opt,eq=optimize(feasible)
    faces=[]
    for j in range(7):
        for direction in (-1,1):
            # For explicit counterexamples put the chosen coordinate slightly BEYOND
            # its requested bound. Slider pair remains on the exact equality manifold.
            at=x0[j]+direction*width[j]*1.001
            box=feasible.copy();box[j]=(at,at)
            result,y=optimize(box)
            faces.append(dict(axis='Joint'+str(j+1) if j<6 else 'opposed_sliders',direction=direction,displacement=(at-x0[j]),potential_delta_J=E(y),mimic_residual=float(y[6]+y[7]),q8=json.dumps(y.tolist()),optimizer_success=bool(result.success),conclusion='ENERGETICALLY_COMPATIBLE_OUTSIDE_STATE' if E(y)<=0 else 'NO_LOW_ENERGY_WITNESS_FROM_THIS_OPTIMIZATION'))
    csvout('ideal_energy_face_witnesses.csv',faces)
    eqbias=statics(eq);residual=eqbias+kg*(eq-q)
    eq_rms=max(np.max(abs(residual[:6])),abs(residual[6]-residual[7]))
    shifted=eq-q
    cert_mgc=[]
    for i in range(8):
        # Lower barrier based on a quadratic minorant for both sides of this face.
        faceLower=.5*beta*kg[i]*max(0,width[i]-abs(offset[i]))**2-energy_offset
        cert_mgc.append(dict(axis=i+1,halfwidth=width[i],unit='rad' if i<6 else 'm',g0_generalized=float(g[i]),weighted_hessian_row_bound=float(Babs[i].sum()),beta=beta,zero_work_abs_displacement_upper=float(bounds[i]),boundary_energy_lower_J=float(faceLower),barrier_positive=bool(faceLower>0)))
    csvout('ideal_energy_axis_bounds.csv',cert_mgc)
    # For a reference with bounded variation and amplitude a, fixed gain potential
    # receives at most sum_i K_i (w_i+a_i) TV_i until first exit. Frozen r has zero TV.
    holdmeta=dict(gravity_gradient_reference=g.tolist(),full_gravity_gradient_finite_difference=gfd.tolist(),mass_matrix=mass.tolist(),mixed_coordinate_mass_eigenvalues_for_diagnostics=np.linalg.eigvalsh(mass).tolist(),
         qacc_at_exact_rest_with_matching_reference=acc.tolist(),qacc_without_constraints_at_same_point=freeacc.tolist(),initial_constraint=con,control_force_at_matching_reference=[0.]*8,
         virtual_equilibrium_exact_mimic_minimizer_q8=eq.tolist(),virtual_equilibrium_delta_q8=shifted.tolist(),equilibrium_residual_tangent_mixed_units=float(eq_rms),equilibrium_generalized_residual=residual.tolist(),optimizer_success=bool(opt.success),
         caution='Constrained zero-speed minimizer is an auxiliary lossless-mimic reference, not a measured initial state and not the finite-impedance discrete equilibrium.',
         still_reference_available_work_J=float(-E(eq)),ideal_energy_assumptions='continuous unforced smooth mechanics; mimic ideal or proven passive; discrete solver energy defect not included',
         gravitational_potential_hessian_abs_upper=C.tolist(),beta=beta,zero_work_axis_radius_about_qref=bounds.tolist(),shifted_ellipsoid_center=offset.tolist(),gravity_energy_offset_bound_J=energy_offset)
    save('zero_step_dynamics.json',dict(model_sha256=sha(xml),scene_sha256=sha(scpath),reference_q8=q.tolist(),candidate_width=width.tolist(),body_inertial_parameters=bodies,
        unit_order=['rad']*6+['m']*2,kp=kg.tolist(),kv=kd.tolist(),ctrlrange=m.actuator_ctrlrange.tolist(),force_range=m.actuator_forcerange.tolist(),joint_force_range=m.jnt_actfrcrange.tolist(),mechanical_limits=m.jnt_range.tolist(),joint_axes=m.jnt_axis.tolist(),
        damping=m.dof_damping.tolist(),armature=m.dof_armature.tolist(),frictionloss=m.dof_frictionloss.tolist(),eq_data=m.eq_data.tolist(),eq_solref=m.eq_solref.tolist(),eq_solimp=m.eq_solimp.tolist(),gear=m.actuator_gear.tolist(),gravity=m.opt.gravity.tolist(),integrator=int(m.opt.integrator),integrator_name=mj.mjtIntegrator(m.opt.integrator).name,
        timestep_s=m.opt.timestep,solver_tolerance=m.opt.tolerance,solver_iterations=m.opt.iterations,na=m.na,actuator_dyntype=m.actuator_dyntype.tolist(),static=holdmeta,api_calls='mj_kinematics, mj_fwdPosition, mj_fwdVelocity, mj_fullM, mj_fwdAcceleration, mj_fwdConstraint',control_buffer_after=d.ctrl.tolist(),physical_steps=0,sim_time_s=float(d.time),control_writes=0))
    assert np.all(d.ctrl==0) and d.time==0
    print('gravity',g,'acc',acc,'eqshift',shifted,'energy',-E(eq),'beta',beta,'bounds',bounds,'negative witnesses',[(x['axis'],x['direction'],x['potential_delta_J']) for x in faces if x['potential_delta_J']<0])
if __name__=='__main__':static_analysis()
