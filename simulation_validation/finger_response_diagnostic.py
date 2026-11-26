"""Finite recorded-state finger diagnosis; separately frozen observational study.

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

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W)); sys.path.insert(0, str(W/'tools'))
from simulation_validation.evidence import checked_path, reference, write_new


def require(ok, why):
    if not ok: raise ValueError(why)


def execute(plan_path, output):
    began = time.monotonic(); deadline = began + 60.
    require(os.environ.get('INTEGRATED_SANDBOX') == '1', 'kernel isolation required')
    cfg = json.loads(plan_path.read_bytes())
    require(cfg['kind'] == 'recorded_finger_response_diagnosis' and cfg['prepared'], 'frozen plan required')
    require(cfg['max_cases'] == 3 and cfg['max_wall_sec'] == 60 and cfg['max_total_steps'] == 3000,
            'exact three-case finite study required')
    require(cfg['max_steps_per_case'] == 1000 and cfg['case_horizon_sec'] == 2., 'finite case bound differs')
    cases = [dict(name='A_original_50Hz_08sec', duration_sec=.8, command_period_steps=10),
             dict(name='B_cadence_500Hz_08sec', duration_sec=.8, command_period_steps=1),
             dict(name='C_duration_50Hz_16sec', duration_sec=1.6, command_period_steps=10)]
    require(cfg['cases'] == cases, 'case factors differ')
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
    model = mj.MjModel.from_xml_path(str(model_path))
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
    limits=cfg['original_engineering_stability_criteria']; summary=[]; total_steps=0
    result=dict(schema=1,kind='recorded_finger_response_diagnosis',criteria=reference(plan_path),cases=summary,
        diagnostic_complete=False,baseline_reproduced=False,simulation_phase_success=None,
        qualification_passed=None,full_task_success=None,complete_task_trials=0,lift_tested=False,
        hardware_connected=False,physical_model_changed=False,qpos_writes_after_initialization=False,
        engineering_error_observational_only=True,source_trajectory_reread=False)
    try:
        for case in cases:
            require(time.monotonic()<deadline, 'total 60s wall budget exhausted')
            data=mj.MjData(model); mj.mj_setState(model,data,initial,8191)
            loaded=np.empty(140); mj.mj_getState(model,data,loaded,8191)
            require(loaded.tobytes()==initial.tobytes(),'snapshot failed exact restoration')
            # Initialization only: fill derived geometry, then restore all
            # integration bytes including recorded qacc_warmstart, as render_state.
            mj.mj_forward(model,data); mj.mj_setState(model,data,initial,8191)
            mj.mj_getState(model,data,loaded,8191); require(loaded.tobytes()==initial.tobytes(),'initial state changed')
            aperture=CadAperture(mj,np,model,palm,[left,right],meshes,data)
            checks=ClosureWorldChecks(engine,np); held=data.ctrl[actuators].copy(); start_gap=float(held[7]-held[6])
            require(start_gap==.05,'original preclose target differs')
            goal=float(cfg['gripper_event']['target_gap_m']); duration=case['duration_sec']
            a=SimpleNamespace(positions=[start_gap],velocities=[0.],accelerations=[0.])
            b=SimpleNamespace(positions=[goal],velocities=[0.],accelerations=[0.])
            coefficients=segment_coefficients(a,b,duration,1); written=held.copy(); words=None
            original_mocap=(data.mocap_pos.copy(),data.mocap_quat.copy())
            row=dict(**case,physical_steps=0,termination='not_started',baseline_matched_steps=0,
                first_1mm_crossing=None,maximum_finger_error_m=0.,first_loaded_contact=None,
                first_any_finger_contact=None,final_contact=None,diagnostic_complete=False)
            summary.append(row); start_time=float(data.time)
            trace_path=output/(case['name']+'.jsonl')
            with trace_path.open('x') as stream:
                for local in range(1,1001):
                    require(time.monotonic()<deadline,'total 60s wall budget exhausted')
                    if (local-1)%case['command_period_steps']==0:
                        stamp=cfg['source_epoch_ns']+round(float(data.time)*1e9)
                        elapsed=(stamp-cfg['gripper_start_ns'])/1e9
                        if local==1: require(round(elapsed*1e9)==cfg['first_command_elapsed_ns'],'source command phase changed')
                        gap=goal if elapsed>=duration else float(_polynomial(coefficients,elapsed/duration)[0])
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
                    detail=dict(local_step=local,source_equivalent_step=cfg['source_step']+local,simulation_time_sec=float(data.time),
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
                    if case['name'].startswith('A_') and local<len(rows):
                        expected=rows[local]
                        dq=float(np.max(np.abs(data.qpos-statepart(expected,mj.mjtState.mjSTATE_QPOS))))
                        dv=float(np.max(np.abs(data.qvel-statepart(expected,mj.mjtState.mjSTATE_QVEL))))
                        exact_ctrl=np.array_equal(data.ctrl,statepart(expected,mj.mjtState.mjSTATE_CTRL))
                        exact_time=float(data.time)==expected['simulation_time_sec']
                        detail['baseline_comparison']=dict(qpos_max_abs=dq,qvel_max_abs=dv,ctrl_exact=bool(exact_ctrl),time_exact=exact_time)
                        if not (exact_ctrl and exact_time and dq<=cfg['baseline_match_qpos_atol'] and dv<=cfg['baseline_match_qvel_atol']):
                            stream.write(json.dumps(detail,allow_nan=False)+'\n')
                            raise ValueError('BASELINE_REPRODUCTION_MISMATCH: no later case/causal interpretation')
                        row['baseline_matched_steps']+=1
                        if local==len(rows)-1: result['baseline_reproduced']=True
                    stream.write(json.dumps(detail,allow_nan=False)+'\n')
                row.update(termination='diagnostic_horizon_completed',diagnostic_complete=True,
                           strict_engineering_finger_tracking_passed=row['first_1mm_crossing'] is None,
                           final_loaded_geometry_failure=loaded_failure,
                           simulated_sec=float(data.time)-start_time,trace=reference(trace_path))
            require(not case['name'].startswith('A_') or result['baseline_reproduced'],'A reproduction incomplete')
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
                      first_1mm_crossing_is_not_a_qualification_pass=True)
        write_new(output/'results.json',result)
    print(json.dumps(dict(diagnostic_complete=result['diagnostic_complete'],baseline_reproduced=result['baseline_reproduced'],
                         total_physical_steps=total_steps,failure=result.get('failure'))))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--criteria',type=Path,required=True)
    args=parser.parse_args(); output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    result=execute(args.criteria,output)
    if not result['diagnostic_complete']: raise SystemExit(1)


if __name__=='__main__': main()
