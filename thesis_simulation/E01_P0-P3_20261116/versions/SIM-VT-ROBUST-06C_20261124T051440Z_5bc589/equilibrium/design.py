"""Design a frozen static operating point on the original bench. Run from a clean 06C copy."""
import csv, hashlib, json, os, sys
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]; versions=ROOT.parent
A=versions/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
B=versions/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
PRE=versions/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def save(name,d):
    p=ROOT/name
    p.write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
used={}
def sealed(p):
    p=p.resolve()
    pack=versions/p.relative_to(versions).parts[0]
    if pack not in used:used[pack]=dict((n,h) for h,n in (l.split('  ',1) for l in (pack/'SHA256SUMS').read_text().splitlines()))
    assert sha(p)==used[pack][p.relative_to(pack).as_posix()],p
    return p
def ah(v):return hashlib.sha256(np.asarray(v,dtype='<f8').tobytes()).hexdigest()
def write_table(name,rows):
    with (ROOT/name).open('x',encoding='utf-8-sig',newline='') as stream:
        out=csv.DictWriter(stream,fieldnames=list(rows[0]))
        out.writeheader();out.writerows(rows)
def main():
    from fractions import Fraction
    src=sealed(PRE/'models/stop_bench/model.xml')
    contract=sealed(PRE/'models/stop_bench/scene_contract.json')
    for name,h in read(contract)['asset_sha256'].items():assert sha(sealed(src.parent/'assets'/name))==h
    args=read(sealed(versions/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/configs/observation_vision.json'))
    sys.path.insert(0,args['mujoco_path']);os.environ['MUJOCO_GL']='disable'
    import mujoco as mj
    assert mj.__version__=='3.2.3' and all(getattr(mj,'get_mjcb_'+s)() is None for s in ['control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter','time'])
    model=mj.MjModel.from_xml_path(str(src));assert model.nplugin==0 and model.nq==model.nv==model.nu==8 and model.neq==1
    q0=np.array(read(contract)['bench_static_inspection_q8'])
    kp=model.actuator_gainprm[:,0]; kv=-model.actuator_biasprm[:,2]
    with np.load(sealed(B/'initial_state_identity/readback/full_states.npz'),allow_pickle=False) as ar:start=ar['bench_source'].copy()
    assert ah(start)==read(sealed(B/'initial_state_identity/readback/receipt.json'))['bench_source_hash']
    spec=int(mj.mjtState.mjSTATE_INTEGRATION)
    counts={'forward':0,'private_imports':0}
    def eval_state(q,r):
        state=start.copy();state[1:9]=q;state[25:33]=r
        data=mj.MjData(model);mj.mj_setState(model,data,state,spec);counts['private_imports']+=1
        confirm=np.zeros_like(state);mj.mj_getState(model,data,confirm,spec);assert np.array_equal(confirm.view('u8'),state.view('u8'))
        assert data.time==0 and not np.any(data.qvel) and not np.any(data.qacc_warmstart)
        mj.mj_forward(model,data);counts['forward']+=1
        assert data.time==0 and data.ncon==0 and data.nefc==1 and data.eq_active[0] and not np.any(data.qvel)
        return state,data
    initial_data=eval_state(q0,q0)[1]
    gravity=initial_data.qfrc_bias.copy()
    J=initial_data.efc_J.copy();assert np.array_equal(J,[0]*6+[1,1])
    # R is based on the frozen diagonal approximate inertia of this equality.
    lo,hi,width,mid,power=model.eq_solimp[0]
    assert mid==.5 and power==2
    tc,zeta=model.eq_solref[0]
    K=1/(hi*max(tc,2*model.opt.timestep)*zeta)**2
    diagonal=initial_data.efc_R[0]*lo/(1-lo)
    def force(e):
        x=min(abs(e)/width,1.)
        impedance=lo+(hi-lo)*(2*x*x if x<=.5 else 1-2*(1-x)**2)
        return -K*e*impedance**2/(diagonal*(1-impedance))
    def candidate(gap_ref):
        r=q0.copy();r[6:]=[-gap_ref,gap_ref];q=r.copy()
        _,guess=eval_state(q,r)
        g=guess.qfrc_bias.copy()
        # Slider gradients do not change with either slider translation; each carries a single fixed mass.
        def residual(e):return kp[6]*e+g[6]+g[7]-2*force(e)
        a,b=-width,width
        assert residual(a)<0<residual(b)
        for _ in range(75):
            c=(a+b)*.5
            if not a<c<b:break
            if residual(c)>=0:b=c
            else:a=c
        lam=force(.5*(a+b));q[6:]=r[6:]+(lam-g[6:])/kp[6:]
        _,probed=eval_state(q,r);r[:6]=q[:6]+probed.qfrc_bias[:6]/kp[:6]
        state,data=eval_state(q,r)
        return q,r,state,data
    rows=[];candidates={}
    for label,opening in [('nominal_edge',.025),('interior_10um',.02499),('interior_100um',.0249)]:
        q,r,state,d=candidate(opening);candidates[label]=(q,r,state,d)
        rows.append(dict(label=label,command_inward_m=.025-opening,eq_residual_m=float(J@q),max_abs_qacc=float(max(abs(d.qacc))),
                    q8=q.tolist(),reference_q8=r.tolist(),remaining_slider_command_room_m=float(min(r[6]-model.actuator_ctrlrange[6,0],model.actuator_ctrlrange[7,1]-r[7])),
                    finger_command_symmetric=bool(r[6]==-r[7]),selected=label=='interior_10um'))
    write_table('equilibrium_search/static_candidates.csv',rows)
    q,r,state,data=candidates['interior_10um']
    old=read(sealed(B/'settling_bounds/static_equilibrium.json'))['equilibrium_points'][0]
    _,old_data=eval_state(np.array(old['root_q8']),q0)
    def properties(d):
        return dict(q8=d.qpos.tolist(),reference_q8=d.ctrl.tolist(),qvel=d.qvel.tolist(),qacc=d.qacc.tolist(),
              qfrc_bias_Nm_N=d.qfrc_bias.tolist(),qfrc_actuator_Nm_N=d.qfrc_actuator.tolist(),qfrc_passive=d.qfrc_passive.tolist(),
              qfrc_constraint=d.qfrc_constraint.tolist(),native_net_force=(d.qfrc_actuator+d.qfrc_passive+d.qfrc_constraint-d.qfrc_bias).tolist(),
              constraint_residual_m=float(d.efc_pos[0]),constraint_force_N=float(d.efc_force[0]),constraint_power_W=float(d.efc_force[0]*d.efc_vel[0]),
              efc_R=float(d.efc_R[0]),native_force_slack=(model.actuator_forcerange[:,1]-abs(d.actuator_force)).tolist(),time=d.time,
              ee_pos_world=d.xpos[model.body('Link6').id].tolist(),camera_pos_world=d.cam_xpos[0].tolist(),camera_rot_world=d.cam_xmat[0].reshape(3,3).tolist(),
              constrained_solver_iterations=d.solver_niter.tolist(),active_contacts=d.ncon)
    save('equilibrium/three_equilibria.json',{'A_original_reference':properties(old_data),'B_adjusted_reference':properties(data),'C_old_108_restored_reference':properties(initial_data)})
    assert np.all(r>=model.actuator_ctrlrange[:,0]) and np.all(r<=model.actuator_ctrlrange[:,1])
    assert np.all(q>model.jnt_range[:,0]) and np.all(q<model.jnt_range[:,1])
    assert abs(r[6]+r[7])==0 and np.max(abs(data.qacc))<1e-8
    np.save(ROOT/'equilibrium/new_initial_108.npy',state,allow_pickle=False)
    old_path=sealed(A/'bench_trajectory/bench_path.npz')
    with np.load(old_path,allow_pickle=False) as archive:
        ref=archive['ref'].copy();time=archive['t_s'].copy()
    assert len(ref)==247 and np.array_equal(ref[0],q0) and not np.any(ref[:,1:] != q0[1:]) and r[0]==ref[0,0]
    ref[:,1:]=r[1:]
    path=ROOT/'equilibrium_search/bench_path.npz';np.savez_compressed(path,t_s=time,ref=ref)
    write_table('equilibrium_search/bench_path.csv',[dict(index=i,time_s=t,**dict(zip(['q1_rad','q2_rad','q3_rad','q4_rad','q5_rad','q6_rad','left_m','right_m'],row))) for i,(t,row) in enumerate(zip(time,ref))])
    save('equilibrium/bound_candidate.json',dict(id='interior_10um_gravity_compensated',model_sha256=sha(src),scene_sha256=sha(contract),
         parent_raw_state_sha256=ah(start),state_vector_sha256=ah(state),initial_state_file_sha256=sha(ROOT/'equilibrium/new_initial_108.npy'),
         parent_path_sha256=sha(old_path),path_sha256=sha(path),q8=q.tolist(),reference_q8=r.tolist(),qvel=[0.]*8,warmstart=[0.]*8,eq_active=1,
         changed_vs_06B_slots=np.flatnonzero(state.view('<u8')!=start.view('<u8')).tolist(),initial_status='designed held state installed and bitwise read back in isolated scratch MjData',
         data=properties(data),kp=kp.tolist(),kv=kv.tolist(),gravity=model.opt.gravity.tolist(),joint_range=model.jnt_range.tolist(),
         reference_range=model.actuator_ctrlrange.tolist(),force_range=model.actuator_forcerange.tolist(),frozen_gear=model.actuator_gear.tolist(),diag_approx=diagonal,
         criterion='choose smallest strictly interior width among the two predeclared interior references; exact static force and kinematic tolerances audited separately',
         calls=counts,integrations=0,dispatches=0,mode='static forward and algebra only'))
    print('bound',q,r, max(abs(data.qacc)),counts)
if __name__=='__main__':main()
