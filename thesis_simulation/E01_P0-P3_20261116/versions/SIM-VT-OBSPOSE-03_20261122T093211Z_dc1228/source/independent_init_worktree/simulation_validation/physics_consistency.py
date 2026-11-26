"""Finite A-model gravity/contact diagnostic, not a real-hardware calibration.

Only the three declared initial target heights differ. After reset all motion
comes from mj_step. No material, solver, actuator or safety-gate tuning.
"""
import argparse
import json
import os
from pathlib import Path
import time
import uuid

from .a_dynamic_model import prepare
from .a_physics_worker import metrics
from .evidence import reference, write_new


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--static-scene', type=Path, required=True)
    parser.add_argument('--static-zip', type=Path, required=True)
    parser.add_argument('--nominal-camera-registration', type=Path, required=True)
    parser.add_argument('--initial-scene', type=Path, required=True)
    args = parser.parse_args()
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    run_id = 'mujoco-'+uuid.uuid4().hex
    c = prepare(output, args.static_scene, args.static_zip, run_id, 'mimic_adjacent_implicit', .045)
    from .nominal_camera import install
    install(c, args.nominal_camera_registration)
    mj, np, m, engine = (c[k] for k in ('mj', 'np', 'model', 'backend'))
    d = mj.MjData(m)
    target = c['target_id']
    joint = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, 'diagnostic_target_free')
    address = int(m.jnt_qposadr[joint]); dof = int(m.jnt_dofadr[joint])
    initial = json.loads(args.initial_scene.read_text())
    if not initial['center_and_visibility_preflight_passed']:
        raise ValueError('scene input was not admitted')
    c['targets'][:6] = initial['initial_arm_joint_positions_rad']
    mass = float(m.body_mass[target]); gravity = m.opt.gravity.copy()
    criteria = dict(schema=1,run_id=run_id,kind='full_A_model_numerical_consistency',
        initial_height_offsets_m=[0., .005, .02],sim_sec_per_case=1.5,max_wall_sec=30.,
        free_acceleration_max_error_m_s2=1e-8,static_contact_relative_force_error=.01,
        final_linear_velocity_max_m_s=1e-4,minimum_free_samples=3,
        mass_kg=mass,gravity_m_s2=gravity.tolist(),source=reference(Path(__file__)),
        initial_scene=reference(args.initial_scene),model=reference(c['scene']/'model.xml'),
        frozen_source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']),
        hardware_calibration=False,grasp_success=None,success_scope='Newtonian numerical consistency only',
        physical_parameters_changed=False,qpos_written_after_reset=False,
        force_convention='mj_contactForce is on geom2; transform contact frame by frame.T',
        documentation='https://mujoco.readthedocs.io/en/3.2.3/computation/')
    write_new(output/'configuration_criteria.json', criteria)
    began = time.monotonic(); all_results = []; sequence = 0
    for cycle, offset in enumerate(criteria['initial_height_offsets_m']):
        directory = output/('case_%02d'%cycle); directory.mkdir()
        mj.mj_resetData(m,d)
        for j,value in zip(c['joints'],c['targets']): d.qpos[m.jnt_qposadr[j]]=value
        d.qpos[address:address+7] = initial['private_object_position_m']+initial['private_object_quaternion_wxyz']
        d.qpos[address+2] += offset
        engine._command_arm_joint_positions(m,d,c['joints'],c['actuators'],c['targets'])
        mj.mj_forward(m,d)
        support_pos = d.mocap_pos.copy(); support_quat=d.mocap_quat.copy()
        write_new(directory/'configuration_criteria.json', dict(criteria,cycle=cycle,offset_m=offset,
            initial_qpos=d.qpos.tolist(),initial_qvel=d.qvel.tolist()))
        events = (directory/'events.jsonl').open('x')
        events.write(json.dumps(dict(event='reset',utc_ns=time.time_ns(),cycle=cycle,offset_m=offset))+'\n')
        costs=[];controller=observation=serialization=publication=0; free_errors=[]; tail=[]
        termination='completed';first_contact=None;maximum_penetration=0.;minimum_z=float(d.xpos[target,2])
        with (directory/'trajectory.jsonl').open('x') as trace:
            try:
                for step in range(round(criteria['sim_sec_per_case']/m.opt.timestep)):
                    if time.monotonic()-began>criteria['max_wall_sec']: raise RuntimeError('WALL_BUDGET')
                    tick=time.perf_counter_ns();before_q=d.qpos.copy();before_v=d.qvel.copy()
                    engine._command_arm_joint_positions(m,d,c['joints'],c['actuators'],c['targets'])
                    if not np.array_equal(d.qpos,before_q) or not np.array_equal(d.qvel,before_v):
                        raise RuntimeError('CONTROLLER_REWROTE_STATE')
                    controller+=time.perf_counter_ns()-tick
                    tick=time.perf_counter_ns();mj.mj_step(m,d);costs.append(time.perf_counter_ns()-tick)
                    tick=time.perf_counter_ns();mj.mj_forward(m,d)
                    if (engine._numerical_instability_events(d) or not np.isfinite(d.qpos).all()
                            or not np.isfinite(d.qvel).all()): raise RuntimeError('NUMERICAL_FAILURE')
                    if (np.any(d.ctrl<m.actuator_ctrlrange[:,0]) or np.any(d.ctrl>m.actuator_ctrlrange[:,1])
                            or np.any(d.actuator_force<m.actuator_forcerange[:,0]-1e-9)
                            or np.any(d.actuator_force>m.actuator_forcerange[:,1]+1e-9)):
                        raise RuntimeError('ACTUATOR_LIMIT')
                    q=np.asarray([d.qpos[m.jnt_qposadr[j]] for j in c['joints']])
                    if np.any(q<m.jnt_range[c['joints'],0]-1e-9) or np.any(q>m.jnt_range[c['joints'],1]+1e-9):
                        raise RuntimeError('JOINT_LIMIT')
                    if (np.any(d.xfrc_applied) or np.any(d.qfrc_applied) or
                            not np.array_equal(d.mocap_pos,support_pos) or not np.array_equal(d.mocap_quat,support_quat)):
                        raise RuntimeError('EXTERNAL_FORCE_OR_SUPPORT_CHANGED')
                    if max(costs[-1:])>2e9: raise RuntimeError('STEP_WATCHDOG')
                    contact_force=np.zeros(3); pairs=[]
                    for i in range(d.ncon):
                        contact=d.contact[i];b1=int(m.geom_bodyid[contact.geom1]);b2=int(m.geom_bodyid[contact.geom2])
                        if target not in (b1,b2): continue
                        force=np.empty(6);mj.mj_contactForce(m,d,i,force)
                        world=contact.frame.reshape(3,3).T@force[:3]*(1 if b2==target else -1)
                        contact_force+=world
                        pairs.append(dict(body1=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b1),
                            body2=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b2),distance_m=float(contact.dist),
                            world_force_on_target_n=world.tolist(),position_m=contact.pos.tolist()))
                        maximum_penetration=max(maximum_penetration,-float(contact.dist))
                    if pairs and first_contact is None: first_contact=float(d.time)
                    error=float(np.linalg.norm(d.qacc[dof:dof+3]-gravity)) if not pairs else None
                    if error is not None: free_errors.append(error)
                    minimum_z=min(minimum_z,float(d.xpos[target,2]))
                    if d.time>criteria['sim_sec_per_case']-.2:
                        tail.append((contact_force.copy(),d.qvel[dof:dof+3].copy()))
                    state=np.empty(c['manifest']['state_size']);mj.mj_getState(m,d,state,c['spec']);sequence+=1
                    row=dict(schema=1,run_id=run_id,model_sha256=c['manifest']['model_sha256'],cycle=cycle,
                        sequence=sequence,simulation_time_sec=float(d.time),state=state.tolist(),
                        target_position_m=d.xpos[target].tolist(),target_velocity_m_s=d.qvel[dof:dof+3].tolist(),
                        target_acceleration_m_s2=d.qacc[dof:dof+3].tolist(),contact_pairs=pairs,
                        ctrl=d.ctrl.tolist(),actuator_force=d.actuator_force.tolist(),mj_step_wall_ns=costs[-1])
                    observation+=time.perf_counter_ns()-tick
                    tick=time.perf_counter_ns();raw=json.dumps(row,separators=(',',':'),allow_nan=False)+'\n'
                    serialization+=time.perf_counter_ns()-tick;tick=time.perf_counter_ns();trace.write(raw)
                    publication+=time.perf_counter_ns()-tick
            except Exception as exc: termination=type(exc).__name__+': '+str(exc)
        relative_force_error=float(np.linalg.norm(np.mean([v[0] for v in tail],axis=0)+mass*gravity)/(mass*np.linalg.norm(gravity))) if tail else None
        end_velocity=float(np.linalg.norm(d.qvel[dof:dof+3]))
        free_pass=(len(free_errors)>=criteria['minimum_free_samples'] and max(free_errors)<criteria['free_acceleration_max_error_m_s2']) if offset else None
        contact_pass=bool(relative_force_error is not None and relative_force_error<criteria['static_contact_relative_force_error']
                          and end_velocity<criteria['final_linear_velocity_max_m_s'])
        result=dict(schema=1,run_id=run_id,cycle=cycle,offset_m=offset,termination=termination,
            real_mj_step_calls=len(costs),free_samples=len(free_errors),free_acceleration_max_error_m_s2=max(free_errors) if free_errors else None,
            freefall_consistent=free_pass,contact_weight_balance_consistent=contact_pass,
            mean_terminal_contact_force_n=np.mean([v[0] for v in tail],axis=0).tolist() if tail else None,
            expected_static_contact_force_n=(-mass*gravity).tolist(),relative_force_error=relative_force_error,
            final_velocity_m_s=end_velocity,first_contact_sim_sec=first_contact,max_penetration_m=maximum_penetration,
            min_target_height_m=minimum_z,model=reference(c['scene']/'model.xml'),
            numeric_checks_passed=termination=='completed' and contact_pass and (free_pass is not False),
            metrics=metrics(costs,float(d.time),controller,observation,serialization,publication,0),
            hardware_calibration=False,success=None,grasp_success=None,full_task_trials=0,
            raw_trajectory=reference(directory/'trajectory.jsonl'))
        write_new(directory/'results.json',result)
        events.write(json.dumps(dict(event='finished',utc_ns=time.time_ns(),termination=termination,steps=len(costs)))+'\n');events.close()
        (directory/'analysis_summary.md').write_text('重力／接触数值一致性：'+str(result['numeric_checks_passed'])+
            '。不是驱动、材料或相机实机标定；不是抓取实验。\n'+json.dumps(result,ensure_ascii=False,indent=2))
        all_results.append(result)
        if termination!='completed':break
    result=dict(schema=1,run_id=run_id,cases=all_results,total_physical_steps=sum(r['real_mj_step_calls'] for r in all_results),
        all_numeric_checks_passed=len(all_results)==3 and all(r['numeric_checks_passed'] for r in all_results),
        model=reference(c['scene']/'model.xml'),hardware_calibrated=False,full_task_trials=0,grasp_success=None)
    write_new(output/'results.json',result)
    print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':main()
