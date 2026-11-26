"""Finite physical controls for the separately frozen closure-phase policy.

No task result, closure qualification or safety-gate override is produced.
Only the diagnostic 1 mm error counter is observational; physical guards stop.
Consumes the small frozen fixture, never reopens its 512 MB source trajectory.
"""
import argparse
import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W)); sys.path.insert(0, str(W/'tools'))
from simulation_validation.evidence import checked_path, reference, write_new


def require(ok, why):
    if not ok: raise ValueError(why)


def execute(plan_path, output):
    began = time.monotonic(); deadline = began + 60.
    require(os.environ.get('INTEGRATED_SANDBOX') == '1', 'kernel isolation required')
    study = json.loads(plan_path.read_bytes())
    require(study['kind'] == 'finite_closure_policy_controls' and study['prepared'], 'frozen four-control plan required')
    require(study['max_cases'] == 4 and study['max_wall_sec'] == 60 and study['max_total_steps'] == 4000,
            'exact four-case finite study required')
    require(study['max_steps_per_case'] == 1000 and study['case_horizon_sec'] == 2., 'finite case bound differs')
    cfg = json.loads(checked_path(study['original_diagnostic_plan']).read_bytes())
    policy = json.loads(checked_path(study['policy_plan']).read_bytes())
    prior = json.loads(checked_path(policy['exact_reproduction_and_physical_contrast']).read_bytes())
    require(prior['diagnostic_complete'] and prior['baseline_reproduced'], 'prior exact A reproduction required')
    require(cfg['kind']=='recorded_finger_response_diagnosis' and cfg['prepared'], 'original snapshot plan required')
    cases = [dict(name='W_withheld_box28_yaw5_open45', initialization='synthetic_heldout', expected_loaded=True),
             dict(name='N_no_actuation_open50', initialization='recorded_snapshot', expected_loaded=False),
             dict(name='N_displaced_target_y010', initialization='synthetic_displaced', expected_loaded=False),
             dict(name='P_original_positive', initialization='recorded_snapshot', expected_loaded=True)]
    require(study['cases']==cases, 'four frozen controls differ')
    fixture = json.loads(checked_path(cfg['checkpoint']).read_bytes())
    rows = [json.loads(line) for line in checked_path(cfg['recorded_window']).read_bytes().splitlines()]
    require(len(rows) == 132 and rows[0] == fixture, 'original checkpoint/window differs')
    require([r['real_mj_step_calls'] for r in rows] == list(range(107310,107442)), 'window not contiguous')
    require(cfg['source_step'] == 107310 and cfg['recorded_last_step'] == 107441, 'wrong fixed source window')
    model_path = checked_path(cfg['model'])
    manifest = json.loads(checked_path(cfg['scene_manifest']).read_bytes())
    require(manifest['model_sha256'] == cfg['model']['sha256'] == fixture['model_sha256'], 'model binding differs')
    require(manifest['run_id'] == fixture['run_id'] == cfg['scene_run_id'], 'original run binding differs')
    require(manifest['state_spec'] == cfg['state_spec'] == 8191 and manifest['state_size'] == cfg['state_size'] == 140,
            'exact recorded integration layout required')
    for rel, digest in manifest['files'].items():
        if rel.startswith('assets/'):
            require(hashlib.sha256((model_path.parent/rel).read_bytes()).hexdigest() == digest, 'asset differs: '+rel)
    codec_path = checked_path(cfg['original_sdk_binary'])
    contract = json.loads(checked_path(cfg['original_feedback_contract']).read_bytes())
    require(contract['binary'] == cfg['original_sdk_binary'] and contract['gripper_stroke_m'] == .05, 'codec binding differs')
    from simulation_validation.a_dynamic_model import load_engine
    from simulation_validation.cad_aperture import CadAperture
    from simulation_validation.closure_world_evidence import ClosureWorldChecks
    from simulation_validation.closure_phase import loaded_opposed_contact
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial
    mj, np, engine = load_engine()
    original_model = mj.MjModel.from_xml_path(str(model_path)); model=original_model
    require(model.opt.timestep == .002 and mj.mj_stateSize(model,8191) == 140, 'compiled timestep/layout differs')
    backend = engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False); backend._mujoco = mj
    names = ['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
    joints = np.array([mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n) for n in names])
    actuators = np.array([mj.mj_name2id(model,mj.mjtObj.mjOBJ_ACTUATOR,n+'_act') for n in names])
    require(np.all(joints >= 0) and np.all(actuators >= 0) and model.nu == 8, 'original eight-axis layout differs')
    qadr, vadr = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
    bid = lambda n: mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,n)
    palm, left, right, target, support = [bid(n) for n in ['Link6','Link7','Link8','diagnostic_target','detected_support']]
    require(min(palm,left,right,target,support) >= 0, 'original world body absent')
    meshes = []
    for finger in (left,right):
        pieces = []
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g]) != finger or (not model.geom_contype[g] and not model.geom_conaffinity[g]): continue
            require(model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH, 'original finger mesh required')
            m = int(model.geom_dataid[g]); a = int(model.mesh_vertadr[m]); n = int(model.mesh_vertnum[m])
            pieces.append((g,model.mesh_vert[a:a+n].copy()))
        require(bool(pieces), 'empty finger collision geometry'); meshes.append(pieces)
    lib = ctypes.CDLL(str(codec_path)); dp=ctypes.POINTER(ctypes.c_double)
    lib.virtual_sdk_encode_decode.argtypes=[dp,ctypes.c_double,dp,ctypes.POINTER(ctypes.c_uint16)]
    lib.virtual_sdk_encode_decode.restype=ctypes.c_int
    def quantize(requested):
        requested=np.ascontiguousarray(requested,dtype=np.float64); written=np.empty(8); words=np.empty(7,dtype=np.uint16)
        ok=lib.virtual_sdk_encode_decode(requested.ctypes.data_as(dp),.05,written.ctypes.data_as(dp),
                                        words.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)))
        require(ok == 1, 'original SDK codec rejected request'); return written,words
    def statepart(row, flag):
        bit=int(flag); offset=mj.mj_stateSize(model,8191 & (bit-1)); count=mj.mj_stateSize(model,8191 & bit)
        return np.asarray(row['state'],dtype=np.float64)[offset:offset+count]
    def measurement(data, aperture):
        pairs=[]
        for i in range(data.ncon):
            ct=data.contact[i]; b1=int(model.geom_bodyid[ct.geom1]); b2=int(model.geom_bodyid[ct.geom2]); force=np.empty(6)
            mj.mj_contactForce(model,data,i,force)
            pairs.append(dict(body1=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,b1) or 'world',
                body2=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,b2) or 'world',distance_m=float(ct.dist),
                position_m=ct.pos.tolist(),normal_contact_frame=ct.frame[:3].tolist(),normal_force_n=float(force[0]),
                target_support=({b1,b2}=={target,support}),target_finger=target in (b1,b2) and any(f in (b1,b2) for f in (left,right))))
        return dict(joint_qpos=data.qpos[qadr].tolist(),joint_qvel=data.qvel[vadr].tolist(),ctrl=data.ctrl.tolist(),
            actuator_force=data.actuator_force.tolist(),target_position_m=data.xpos[target].tolist(),
            aperture_m=float(aperture.measure(data)),contact_pairs=pairs,
            support_contact=any(p['target_support'] and p['normal_force_n']>0 for p in pairs))
    initial=np.asarray(fixture['state'],dtype=np.float64); require(initial.shape==(140,) and np.isfinite(initial).all(),'invalid snapshot')
    # Verify the gripped object axis from actual restored geometry, not names.
    probe=mj.MjData(model); mj.mj_setState(model,probe,initial,8191); mj.mj_forward(model,probe)
    object_geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    free_joint=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,'diagnostic_target_free')
    require(object_geom>=0 and free_joint>=0 and model.jnt_type[free_joint]==mj.mjtJoint.mjJNT_FREE,'original target layout differs')
    free_q=int(model.jnt_qposadr[free_joint]); free_v=int(model.jnt_dofadr[free_joint])
    jaw=-probe.xmat[palm].reshape(3,3)[:,1].copy()
    dots=probe.geom_xmat[object_geom].reshape(3,3).T@jaw
    require(int(np.argmax(np.abs(dots)))==1 and abs(dots[1])>.99,'30mm jaw-side axis is not original local y')
    require(np.array_equal(model.geom_size[object_geom],np.array([.02,.015,.00625])),'original box half sizes differ')
    axis_audit=dict(jaw_axis_base=jaw.tolist(),geom_local_axis_dot_jaw=dots.tolist(),selected_local_axis=1,
        source_half_sizes_m=model.geom_size[object_geom].tolist(),derived_half_sizes_m=[.02,.014,.00625],
        source_projected_jaw_width_m=float(2*np.sum(np.abs(dots)*model.geom_size[object_geom])),physics_steps=0)
    # Recompile the single geom size change so broadphase constants are valid.
    # Explicit original inertial makes mass/inertia independent of geom density.
    xml=ET.fromstring(model_path.read_bytes()); geom=xml.find(".//geom[@name='target_obb']")
    require(geom is not None and geom.get('type')=='box','single source box geom required')
    geom.set('size','0.02 0.014 0.00625'); derived=ET.tostring(xml,encoding='utf-8')
    derived_path=output/'withheld_model.xml'; derived_path.write_bytes(derived)
    assets={rel:(model_path.parent/rel).read_bytes() for rel in manifest['files'] if rel.startswith('assets/')}
    for rel,raw in assets.items():
        destination=output/rel; destination.parent.mkdir(parents=True,exist_ok=True)
        destination.write_bytes(raw)
        require(hashlib.sha256(destination.read_bytes()).hexdigest()==manifest['files'][rel],'derived asset copy differs')
    withheld_model=mj.MjModel.from_xml_path(str(derived_path))
    fixed_fields=('body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat','jnt_type','jnt_range',
                  'dof_damping','geom_friction','geom_bodyid','geom_contype','geom_conaffinity','eq_data','eq_solref',
                  'eq_solimp','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','actuator_forcerange')
    for field in fixed_fields: require(np.array_equal(getattr(model,field),getattr(withheld_model,field)),'derived compiled field changed: '+field)
    expected_sizes=model.geom_size.copy();expected_sizes[object_geom,1]=.014
    require(np.array_equal(expected_sizes,withheld_model.geom_size),'derived geometry changed more than one half-size')
    require(withheld_model.opt.timestep==model.opt.timestep and int(withheld_model.opt.integrator)==int(model.opt.integrator),'derived solver changed')
    limits=cfg['original_engineering_stability_criteria']; summary=[]; total_steps=0
    result=dict(schema=1,kind='finite_closure_policy_controls',criteria=reference(plan_path),cases=summary,
        original_diagnostic_plan=study['original_diagnostic_plan'],policy_plan=study['policy_plan'],
        axis_audit=axis_audit,withheld_derived_xml=reference(derived_path),source_model=cfg['model'],
        diagnostic_complete=False,baseline_reproduced=False,simulation_phase_success=None,
        qualification_passed=None,full_task_success=None,complete_task_trials=0,lift_tested=False,
        hardware_connected=False,only_withheld_geometry_changed=True,qpos_writes_after_initialization=False,
        engineering_error_observational_only=True,source_trajectory_reread=False)
    try:
        for case in cases:
            require(time.monotonic()<deadline, 'total 60s wall budget exhausted')
            model=withheld_model if case['name'].startswith('W_') else original_model
            data=mj.MjData(model); mj.mj_setState(model,data,initial,8191)
            loaded=np.empty(140); mj.mj_getState(model,data,loaded,8191)
            require(loaded.tobytes()==initial.tobytes(),'snapshot failed exact restoration')
            # Initialization only: fill derived geometry, then restore all
            # integration bytes including recorded qacc_warmstart, as render_state.
            mj.mj_forward(model,data); mj.mj_setState(model,data,initial,8191)
            mj.mj_getState(model,data,loaded,8191); require(loaded.tobytes()==initial.tobytes(),'initial state changed')
            interventions=[]
            if case['name'].startswith('W_'):
                # Synthetic initialization only: arm pose/velocity are retained;
                # finger and free-object initialization is explicitly constructed.
                old_quat=data.qpos[free_q+3:free_q+7].copy(); yaw=math.radians(5.)
                rot=np.array([math.cos(yaw/2),0.,0.,math.sin(yaw/2)]); new_quat=np.empty(4)
                mj.mju_mulQuat(new_quat,rot,old_quat); new_quat/=np.linalg.norm(new_quat)
                data.qpos[free_q+3:free_q+7]=new_quat
                data.qpos[qadr[-2:]]=[-.0225,.0225]; data.qvel[vadr[-2:]]=0.
                data.qvel[free_v:free_v+6]=0.; data.ctrl[actuators[-2:]]=[-.0225,.0225]
                data.qacc_warmstart[:]=0.
                interventions=['geom local-y full size30mm->28mm','world+z yaw+5deg left quaternion multiplication',
                    'finger qpos/ctrl opening45mm','finger/free-object qvel zero','warmstart cache zero at synthetic initialization']
            elif case['name']=='N_displaced_target_y010':
                data.qpos[free_q+1]+=.10
                interventions=['free-object world+y position+0.10m only; all other integration values retained']
            # Populate derived caches for synthetic states without claiming an
            # exact history restoration. Preserve the constructed integration bytes.
            if interventions:
                synthetic=np.empty(140);mj.mj_getState(model,data,synthetic,8191)
                mj.mj_forward(model,data);mj.mj_setState(model,data,synthetic,8191)
            init_state=np.empty(140);mj.mj_getState(model,data,init_state,8191)
            init_ref=write_new(output/(case['name']+'_initial.json'),dict(schema=1,kind=case['initialization'],
                constructed=bool(interventions),historical_state_claimed=not bool(interventions),interventions=interventions,
                state_spec=8191,state_size=140,state=init_state.tolist(),source_checkpoint=cfg['checkpoint'],
                model=(reference(derived_path) if case['name'].startswith('W_') else cfg['model']),physics_steps=0))
            aperture=CadAperture(mj,np,model,palm,[left,right],meshes,data)
            checks=ClosureWorldChecks(engine,np); held=data.ctrl[actuators].copy(); start_gap=float(held[7]-held[6])
            require(abs(start_gap-(.045 if case['name'].startswith('W_') else .05))<1e-15,'preclose opening differs')
            goal=float(cfg['gripper_event']['target_gap_m']); duration=.8
            a=SimpleNamespace(positions=[start_gap],velocities=[0.],accelerations=[0.])
            b=SimpleNamespace(positions=[goal],velocities=[0.],accelerations=[0.])
            coefficients=segment_coefficients(a,b,duration,1); written=held.copy(); words=None
            original_mocap=(data.mocap_pos.copy(),data.mocap_quat.copy())
            row=dict(**case,initial_state=init_ref,physical_model_changed=case['name'].startswith('W_'),
                duration_sec=.8,command_period_steps=10,physical_steps=0,termination='not_started',baseline_matched_steps=0,
                first_1mm_crossing=None,maximum_finger_error_m=0.,first_loaded_contact=None,
                first_any_finger_contact=None,final_contact=None,diagnostic_complete=False)
            summary.append(row); start_time=float(data.time)
            trace_path=output/(case['name']+'.jsonl')
            with trace_path.open('x') as stream:
                for local in range(1,1001):
                    require(time.monotonic()<deadline,'total 60s wall budget exhausted')
                    if (local-1)%10==0:
                        stamp=cfg['source_epoch_ns']+round(float(data.time)*1e9)
                        elapsed=(stamp-cfg['gripper_start_ns'])/1e9
                        if local==1: require(round(elapsed*1e9)==cfg['first_command_elapsed_ns'],'source command phase changed')
                        gap=(start_gap if case['name']=='N_no_actuation_open50' else
                             goal if elapsed>=duration else float(_polynomial(coefficients,elapsed/duration)[0]))
                        requested=held.copy(); requested[-2:]=[-gap/2.,gap/2.]; written,words=quantize(requested)
                        require(np.array_equal(written[:6],held[:6]),'held arm SDK words changed')
                    before_q=data.qpos.copy(); before_v=data.qvel.copy()
                    backend._command_arm_joint_positions(model,data,joints,actuators,written)
                    require(np.array_equal(before_q,data.qpos) and np.array_equal(before_v,data.qvel),'controller rewrote state')
                    require(np.isfinite(data.ctrl).all() and np.all(data.ctrl>=model.actuator_ctrlrange[:,0])
                            and np.all(data.ctrl<=model.actuator_ctrlrange[:,1]),'CONTROL_LIMIT')
                    before=float(data.time); tick=time.perf_counter_ns(); mj.mj_step(model,data); cost=time.perf_counter_ns()-tick
                    total_steps+=1; row['physical_steps']+=1
                    require(cost<=2_000_000_000 and float(data.time)>before,'STEP_WATCHDOG_OR_CLOCK')
                    require(not backend._numerical_instability_events(data),'MUJOCO_NUMERICAL_INSTABILITY')
                    require(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(),'NONFINITE_STATE')
                    mj.mj_forward(model,data); m=measurement(data,aperture); q=np.asarray(m['joint_qpos']); v=np.asarray(m['joint_qvel'])
                    require(m['aperture_m']<=.05+1e-9,'PHYSICAL_APERTURE_LIMIT')
                    require(np.all(q>=model.jnt_range[joints,0]-1e-9) and np.all(q<=model.jnt_range[joints,1]+1e-9),'PHYSICAL_JOINT_LIMIT')
                    require(np.all(data.actuator_force>=model.actuator_forcerange[:,0]-1e-9)
                            and np.all(data.actuator_force<=model.actuator_forcerange[:,1]+1e-9),'ACTUATOR_FORCE_LIMIT')
                    require(np.array_equal(data.mocap_pos,original_mocap[0]) and np.array_equal(data.mocap_quat,original_mocap[1])
                            and not np.any(data.xfrc_applied) and not np.any(data.qfrc_applied),'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE')
                    require(np.max(np.abs(v[:6]))<=limits['max_arm_speed_rad_s'],'ARM_SPEED_DIVERGENCE')
                    require(np.max(np.abs(q[:6]-written[:6]))<=limits['max_arm_error_rad'],'ARM_TRACKING_ERROR')
                    require(abs(float(q[6]+q[7]))<=limits['max_mimic_residual_m'],'FINGER_MIMIC_RESIDUAL')
                    failure=checks.observe(m,-data.xmat[palm].reshape(3,3)[:,1].copy(),'COMPLIANT_CLOSE')
                    require(failure is None,str(failure))
                    error=float(np.max(np.abs(q[6:]-written[6:])))
                    detail=dict(local_step=local,diagnostic_step=local,simulation_time_sec=float(data.time),
                        source_elapsed_from_checkpoint_sec=float(data.time)-start_time,finger_error_m=error,
                        ctrl=data.ctrl.tolist(),qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),
                        sdk_words=words.tolist(),contact=checks.last,mj_step_wall_ns=cost)
                    row['maximum_finger_error_m']=max(row['maximum_finger_error_m'],error)
                    if error>limits['max_finger_error_m'] and row['first_1mm_crossing'] is None:
                        row['first_1mm_crossing']=detail.copy()
                    contact=checks.last; cl=contact['classification']; grip=contact['gripper']
                    if (cl['left_contact'] or cl['right_contact']) and row['first_any_finger_contact'] is None:
                        row['first_any_finger_contact']=detail.copy()
                    try:
                        loaded_opposed_contact(contact); loaded_failure=None
                    except (KeyError,TypeError,ValueError) as exc:
                        loaded_failure=str(exc)
                    detail['independent_loaded_geometry_failure']=loaded_failure
                    if loaded_failure is None and row['first_loaded_contact'] is None:
                        row['first_loaded_contact']=detail.copy()
                    row['final_contact']=contact
                    if case['name']=='P_original_positive' and local<len(rows):
                        expected=rows[local]
                        dq=float(np.max(np.abs(data.qpos-statepart(expected,mj.mjtState.mjSTATE_QPOS))))
                        dv=float(np.max(np.abs(data.qvel-statepart(expected,mj.mjtState.mjSTATE_QVEL))))
                        exact_ctrl=np.array_equal(data.ctrl,statepart(expected,mj.mjtState.mjSTATE_CTRL))
                        exact_time=float(data.time)==expected['simulation_time_sec']
                        detail['baseline_comparison']=dict(qpos_max_abs=dq,qvel_max_abs=dv,ctrl_exact=bool(exact_ctrl),time_exact=exact_time)
                        if not (exact_ctrl and exact_time and dq<=cfg['baseline_match_qpos_atol'] and dv<=cfg['baseline_match_qvel_atol']):
                            stream.write(json.dumps(detail,allow_nan=False)+'\n')
                            raise ValueError('ORIGINAL_POSITIVE_REPRODUCTION_MISMATCH: no causal interpretation')
                        row['baseline_matched_steps']+=1
                        if local==len(rows)-1: result['baseline_reproduced']=True
                    stream.write(json.dumps(detail,allow_nan=False)+'\n')
                row.update(termination='diagnostic_horizon_completed',diagnostic_complete=True,
                           final_loaded_observed=loaded_failure is None,
                           negative_control_rejected_loaded=(not case['expected_loaded'] and loaded_failure is not None),
                           expected_contact_outcome_observed=((loaded_failure is None and row['first_loaded_contact'] is not None)
                               if case['expected_loaded'] else (loaded_failure is not None and row['first_loaded_contact'] is None)),
                           strict_engineering_finger_tracking_passed=row['first_1mm_crossing'] is None,
                           final_loaded_geometry_failure=loaded_failure,
                           simulated_sec=float(data.time)-start_time,trace=reference(trace_path))
            require(case['name']!='P_original_positive' or result['baseline_reproduced'],'original positive reproduction incomplete')
        require(time.monotonic()<deadline,'total 60s wall budget exhausted before completion')
        result['diagnostic_complete']=True
    except Exception as exc:
        result['failure']=dict(type=type(exc).__name__,reason=str(exc))
        if summary: summary[-1].update(termination=str(exc),diagnostic_complete=False)
    finally:
        if time.monotonic()>=deadline:
            result['diagnostic_complete']=False
            result.setdefault('failure',dict(type='TimeoutError',reason='total 60s diagnostic wall budget exhausted'))
        result.update(total_physical_steps=total_steps,wall_sec=time.monotonic()-began,
                      first_1mm_crossing_is_not_a_qualification_pass=True,
                      physical_control_expectations_met=bool(result['diagnostic_complete'] and result['baseline_reproduced']
                          and len(summary)==4 and total_steps==4000
                          and all(r.get('expected_contact_outcome_observed') is True for r in summary)))
        write_new(output/'results.json',result)
    print(json.dumps(dict(diagnostic_complete=result['diagnostic_complete'],baseline_reproduced=result['baseline_reproduced'],
                         total_physical_steps=total_steps,failure=result.get('failure'))))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--criteria',type=Path,required=True)
    args=parser.parse_args(); output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    result=execute(args.criteria,output)
    if not (result['diagnostic_complete'] and result['physical_control_expectations_met']): raise SystemExit(1)


if __name__=='__main__': main()
