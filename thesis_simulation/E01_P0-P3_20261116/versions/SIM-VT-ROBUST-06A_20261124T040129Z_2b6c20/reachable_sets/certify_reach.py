"""Finite reference work, conditional energy and kinetic bounds, and native fail-closed certificate."""
import csv,hashlib,json,math
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent
ROOT=OUT.parent
PREP=ROOT.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
def read(p):return json.loads(p.read_bytes())
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,d):p.write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def rows(p,v):
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(v[0]));w.writeheader();w.writerows(v)
def main():
    native=read(OUT/'zero_step_dynamics.json')
    domain=read(ROOT/'local_safe_domain/local_safe_domain.json')
    proof=read(ROOT/'local_safe_domain/geometry_proof.json')
    q=np.array(domain['center']);w=np.array(domain['half_width_design']);g=np.array(native['static']['gravity_gradient_reference'])
    k=np.array(native['kp']); assert np.array_equal(q,native['reference_q8']) and np.array_equal(w,[.015,.018,.020,.015,.016,.016,.008,.008])
    assert proof['unresolved_pairs']==0 and proof['conservative_minimum_m']>0
    C=np.array(native['static']['gravitational_potential_hessian_abs_upper'])
    # Increase each slide offset bound in all ancestor angle/angle entries.
    body={b['name']:b for b in native['body_inertial_parameters']}
    grav=np.linalg.norm(native['gravity'])
    for name,idx in [('Link7',6),('Link8',7)]:
        C[1:6,1:6]+=grav*body[name]['mass_kg']*(w[idx]-native['candidate_width'][idx])
    curv=C/np.sqrt(k[:,None]*k)
    beta=1-max(curv.sum(axis=1))
    # Outward slack for floating arithmetic, recorded separately from physical modeling.
    # 1e-10*scale downward/upward is engineering numerical allowance, not validated native integration error.
    beta=float(np.nextafter(beta-1e-10,-np.inf))
    center=-g/(beta*k);eg=sum(g*g/k)/(2*beta)
    barrier=.5*beta*k*np.maximum(0.,w-abs(center))**2-eg
    reserve=1e-9 # includes reported decimal rounding; not a numerical solver budget.
    cap=float(min(barrier)-reserve)
    K=k[0];A=.000150
    # The J1 reference goes 0,+A,-A,0. For any prefix, reference L1 variation <=4A,
    # residual r relative to the fixed center <=A. Frozen r adds no work thereafter.
    Amax=(2*cap/K)/(5*w[0]+math.sqrt((5*w[0])**2+16*cap/K))
    injected=K*(w[0]+A)*(4*A)
    recenter=K*w[0]*A
    budget=float(injected+recenter+reserve)
    xbound=abs(center)+np.sqrt(2*(eg+budget)/(beta*k))
    assert all(xbound<w) and max((w+A)*k-np.array(native['force_range'])[:,1])<0
    # Kinetic global conservative pointwise envelopes for ideal model only.
    bnames=['Link'+str(i) for i in range(1,9)]
    vfactor=[]
    for i,name in enumerate(bnames):
        b=body[name];parent=body[b['parent']]
        if i<6:
            term=1/min(b['inertia_principal_kg_m2'])
            if parent['mass_kg']>0:term+=1/min(parent['inertia_principal_kg_m2'])
        else:
            distance=np.linalg.norm(b['body_offset'])+abs(q[i])+w[i]+np.linalg.norm(b['inertial_offset'])+np.linalg.norm(parent['inertial_offset'])
            term=1/b['mass_kg']+1/parent['mass_kg']+distance**2/min(parent['inertia_principal_kg_m2'])
        vfactor.append(term)
    bound_velocity=np.sqrt(2*(eg+budget)*np.asarray(vfactor))
    path=ROOT/'bench_trajectory/bench_path.npz'
    pfile=read(path.with_name('bench_path_manifest.json'))
    assert h(path)==pfile['files']['bench_path.npz']
    with np.load(path,allow_pickle=False) as array:
        refs=array['ref'];times=array['t_s'];tv=np.abs(np.diff(refs,axis=0)).sum(axis=0)
        assert np.all(refs[:,1:]==q[1:]) and np.max(abs(refs[:,0]-q[0]))<=A+2e-15 and tv[0]<=4*A+2e-14
        path_bound=dict(sha256=h(path),manifest_sha256=h(path.with_name('bench_path_manifest.json')),rows=len(refs),
             intervals=len(refs)-1,reference_span_s=float(times[-1]-times[0]),measured_total_variation=tv.tolist())
    remaining=float(min(barrier)-budget)
    soft_slices=list(csv.DictReader((OUT/'soft_storage_slice.csv').open()))
    beyond=[r for r in soft_slices if float(r['position_storage_slice_J'])>=remaining and float(r['signed_residual_m'])>0]
    assert beyond
    budget_test=dict(remaining_J=remaining,first_positive_sample_whose_equality_storage_slice_exceeds_remaining=beyond[0],
        per_transition_allowance_if_all_unspent_budget_allocated_to_positive_energy_defect_J={str(n):remaining/n for n in (path_bound['intervals'],path_bound['intervals']+50,path_bound['intervals']+250,1000)},
        qualification='Upper target only; reserve a separately proven term for soft-storage/coupling, solver and initialization variation. Hold duration presently unbounded.',
        proposed_quantity='Bound S(q,e)=integral_0^e[-lambda_position(q,z)]dz and its cross work with other q; include free-acceleration coupling, soft damping, actuator saturation and S endpoint terms. Then verify interval upper residual of the extended energy over EACH native implicitfast transition including soft constraint solve, warmstart, and roundoff. Sum positive parts plus delayed-reference work before certifying finite time and settle.')
    save(OUT/'native_error_budget_target.json',budget_test)
    phases=[('startup_exact_rest',0.,0.),('running_any_prefix',4*A,A),('request_to_accept',4*A,A),('accept_to_freeze',4*A,A),
            ('freeze_to_arm_settled',4*A,A),('freeze_to_finger_settled',4*A,A),('hold_after_settled',4*A,A)]
    rs=[];cs=[]
    for stage,tv,offset in phases:
        W=K*(w[0]+A)*tv+K*w[0]*offset+reserve
        for i,name in enumerate(domain['axes']):
            startup=stage=='startup_exact_rest'
            a=0. if startup else abs(center[i])+math.sqrt(2*(eg+W)/(beta*k[i]))
            speed=0. if startup else math.sqrt(2*(eg+W)*vfactor[i])
            rs.append(dict(phase=stage,axis=name,coordinate_unit=domain['units'][i],TV_J1_prefix_upper_rad=tv,reference_offset_J1_upper_rad=offset,
                  ideal_q_min=q[i]-a,ideal_q_max=q[i]+a,ideal_abs_dq_upper=speed,geometric_halfwidth=w[i],ideal_remaining_coordinate_margin=w[i]-a,
                  native_q_lower=(q[i] if startup else ''),native_q_upper=(q[i] if startup else ''),
                  native_dq_abs_upper=(0 if startup else ''),native_stop_time_bound_s='',status='DESIGN_INITIAL_CONDITION_ONLY' if startup else 'CONDITIONAL_CONTINUOUS_ONLY',
                  scope='exact ideal initial condition assumed, not dynamically restored' if startup else 'ideal continuous passive mechanics; actual discrete state enclosure and duration unavailable'))
        cs.append(dict(phase=stage,ideal_domain_containment='YES',conditional_lower_m=proof['conservative_minimum_m'],limiting_pair=json.dumps(proof['limiting_pair']),
                native_dynamic_clearance_lower_m='',status='CONDITIONAL_ONLY',scope='if physical q actually belongs to certified rectangle'))
    rows(OUT/'stop_reachable_set.csv',rs);rows(OUT/'clearance_over_reachable_set.csv',cs)
    records={}
    for name in ('OBSPOSE03_SETTLE','M3_INDEP_SETTLE','M3_REAPPEAR_SETTLE'):
        p=ROOT.parent/'SIM-VT-ROBUST-05_20261123T073404Z_744712/raw_index'/(name+'.npz')
        assert h(p)+'  raw_index/'+p.name in (p.parents[1]/'SHA256SUMS').read_text().splitlines()
        with np.load(p,allow_pickle=False) as x:
            records[name]=dict(path=str(p),sha256=h(p),n=len(x['ctrl']),qref_equal=bool(np.all(x['ctrl']==q)),
                max_abs_actual_from_own_reference=np.max(abs(x['q_actual']-x['ctrl']),axis=0).tolist(),max_abs_qvel=np.max(abs(x['v_actual']),axis=0).tolist(),
                source_group=str(x['source_group_id'].item()),scope='historical preparatory states; not a guaranteed bound')
    save(OUT/'history_observed_only.json',records)
    alt=read(OUT/'alternative_historical_state.json')
    native_source=ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/api_audit/upstream_3.2.3/src/engine/engine_forward.c'
    entry='api_audit/upstream_3.2.3/src/engine/engine_forward.c'
    assert h(native_source)+'  '+entry in (ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/SHA256SUMS').read_text().splitlines()
    historical_receipt=PREP/'isolation/probe_xmcbi0_h/measured/metrics.json'
    hist_clock=read(historical_receipt)['stops'][0]['intervals']
    soft=list(csv.DictReader((OUT/'soft_constraint_power_witness.csv').open()))
    model=dict(analysis='frozen bench continuous-energy sufficient condition + native zero-step dynamic operator audit',
            state=['q8','dq8','r8','reference index/lease/queue generation','stop latch, ack/freeze and independent settle state','qacc_warmstart and solver memory','soft mimic residual and velocity'],
            activation_state_count=native['na'],dyn_source_file='zero_step_dynamics.json',units={'arm':'rad, rad/s, N*m','fingers':'m, m/s, N','work':'J','step':'integer','sim_clock':'s','wall_clock':'monotonic ns'},
            force_law='tau_i=clip(kp_i*(r_i-q_i)-kv_i*dq_i, force limits); r is separately within ctrlrange; joint gearing is 1.',
            equations={'continuous':'M(q) qdd + bias(q,v) = tau + passive + J^T lambda','frozen_mechanical_energy':'V0(q)=U_g+0.5*(q-q0)^T*K*(q-q0); T=0.5*v^T*M*v',
                'hessian_bound':'For each rotated link translation t, each pair of ancestor angular derivatives has norm <= |t|. Slide derivatives contribute <=1 per ancestor. Sum |g|*mass*lever for each COM; q1 rotation about world vertical leaves U_g invariant.',
                'minorant':'V0(q)-V0(q0) >= g0 dot x + beta/2 * x^T K x, beta=1-max row sum of K^(-1/2) C K^(-1/2). Completing square yields per-axis coordinate bound.',
                'work':'For amplitudes a_i, total variations TV_i, W<=sum K_i[(w_i+a_i)TV_i + w_i*a_i]. Second term returns from moving-reference potential to frozen center metric. Frozen reference adds no subsequent variation.',
                'velocity':'For revolutes v_i=n dot (omega_child-omega_parent). For sliders v_i=e dot(v_COM_child-v_COM_parent-omega_parent cross deltaCOM). Weighted Cauchy and T bound yield joint velocity envelopes; values are not command limits or actual stopping times.',
                'saturation':'Within certified rectangle and candidate reference the static spring is unsaturated. clip(-kx-kv*v)-clip(-kx) has sign opposing v. Saturated velocity damping alone still dissipates power in the continuous ideal case.'},
            ideal_assumptions=['exact q=q_ref, dq=0 initial state, no energy in hidden modes','continuous mechanics, or equality has a proved passive storage function with known included initial and terminal energy','no unmodeled work from constraints, discretization, roundoff or queue disturbance; each reference row belongs to ordered prefix','no allowed external actuation/contact; fixed gravity and thresholds not altered'],
            hessian_upper_abs=C.tolist(),beta_lower_with_rounding_cushion=beta,gravity_offset_ellipsoid_J=eg,numerical_design_reserve_J=reserve,barrier_by_axis_J=barrier.tolist(),boundary_J_after_arithmetic_reserve=cap,
            frozen_path=path_bound,path=dict(axis='Joint1',a_rad=A,a_max_ideal_strict_rad=float(Amax),r0_to_waypoint_offsets_rad=[0,A,-A,0],max_total_variation_rad=4*A,any_prefix_reference_work_bound_J=float(injected),recenter_bound_J=float(recenter),
                combined_budget_including_arithmetic_cushion_J=budget,remaining_budget_for_nonideal_terms_J=float(min(barrier)-budget)),
            zero_delay_not_assumed=True,delay=dict(reference_grid_s=.002,historical_bench_static_wall_request_to_accept_ns=hist_clock['request_to_accept']['wall_ns'],historical_bench_static_wall_accept_to_freeze_ns=hist_clock['accept_to_freeze']['wall_ns'],
              historical_wall_is_worst_case=False,sim_clock_at_both_static_events_s=0,
              max_queue='software STOP invalidates old lease; bounded path total variation covers any lawful prefix including last accepted reference. This does not establish the last physically written reference or a native wall-time maximum.',
              actual_running_wall_ack_upper_ns=None,actual_freeze_wall_upper_ns=None,arm_settle_time_upper_s=None,finger_settle_time_upper_s=None),
            native_implicitfast_evidence={'path':str(native_source),'sha256':h(native_source),'landmarks':'mj_fwdConstraint 641-711, mj_advance 726-750, mj_implicitSkip 935-996: smooth + constraint force, bias derivative skipped, modified mass factor/solve, velocity update then position advance',
            'missing':'No bound established on summed discrete work, velocity-dependent inertia/freezing defect, soft equality storage exchange, solver tolerance and floating error over run + HOLD. Solver residual tolerance is not energy in J. Interval step inclusion must include warmstart, actuator saturation, constraint and terminal condition.'},
            historical_alternative=dict(record='alternative_historical_state.json',ideal_energy_change_J=alt['total_reduced_energy_relative_to_reference_J'],actual_velocity_zero=alt['zero_velocity_at_archived_endpoint'],authorized_same_scene_start=False),
            instantaneous_nonpassive_power_W=max(float(z['spring_gravity_kinetic_energy_rate_W']) for z in soft),
            full_rate_binding='Six arm limits in PREP/configs/planning_limit_provenance.json constrain reference motion only; fixed slider commands have zero input rate but permit measured movement.',
            physical_steps=0,ctrl_writes=0)
    save(OUT/'reachable_set_model.json',model)
    cert=dict(status='BLOCKED',native_stop_reachable_set_subset_of_local_safe_domain='UNPROVEN',first_integration='BLOCKED',
         continuous_ideal_model='PASS_CONDITIONAL',hardware_safety_claim=False,ideal_local_geometry_lower_m=proof['conservative_minimum_m'],
         ideal_coordinate_max_deviation=xbound.tolist(),ideal_velocity_upper=bound_velocity.tolist(),axis_units=domain['units'],
         frozen_path=path_bound,remaining_budget_analysis='native_error_budget_target.json',path_amplitude_J1_rad=A,conditional_amplitude_strict_upper_J1_rad=float(Amax),
         min_nonideal_budget_remaining_J=model['path']['remaining_budget_for_nonideal_terms_J'],native_nonideal_energy_upper_J=None,
         native_stopping_time_bound_s=None,native_hold_drift_bound=None,controller_ack_wall_bound_ns=None,
         actual_post_stop_clearance_bound_m=None,collision_observed_in_proposed_actual_trajectory=None,native_physical_trial_count=0,
         missing_invariants=['qualified native discrete transition/storage or validated finite-horizon interval enclosure','initial and time-evolving equality storage, warmstart and numerical energy defect','physical eight-axis settling and hold bounds; end-to-end stop acceptance bound with unique actual writer'],
         provenance={str(p.relative_to(ROOT)):h(p) for p in [OUT/'reachable_set_model.json',OUT/'zero_step_dynamics.json',OUT/'soft_constraint_power_witness.csv',OUT/'soft_storage_slice.csv',OUT/'native_error_budget_target.json',path,OUT/'stop_reachable_set.csv',OUT/'clearance_over_reachable_set.csv',ROOT/'local_safe_domain/local_safe_domain.json',ROOT/'local_safe_domain/geometry_proof.json']})
    save(OUT/'stop_reachable_set_certificate.json',cert)
    print(cert['status'],model['path'],xbound)
if __name__=='__main__':main()
