"""Qualify one new camera-start carton approach with original MoveIt/FCL."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'source_snapshot/native'))
from pilot01_readonly import DT, MODEL, NAMES, REUSE, Native, Preview, ispass, need, normalize_trajectory, sha, write
from plan_contact_approach import stitch
from plan_quality_trajectory import format_sections, verify_references
from select_trajectory_stimuli import projection
from reappear_geometry import Projector,choose


def read(path):
    return json.loads(path.read_bytes())


def ref(p):
    return dict(path=p.relative_to(ROOT).as_posix(), sha256=sha(p))


def bind_file(record):
    p = Path(record['path'])
    p = p if p.is_absolute() else ROOT / p
    need(sha(p) == record['sha256'], f'Bound dependency changed: {p}')
    return p


def witness(mj, np, camera, source, guard, closure, arm, label, preview_live_closure):
    spec = mj.mjtState.mjSTATE_INTEGRATION
    exact = np.asarray(source['state'], dtype=np.float64)
    d = mj.MjData(camera.model)
    mj.mj_setState(camera.model, d, exact, spec)
    restored = np.empty_like(exact)
    mj.mj_getState(camera.model, d, restored, spec)
    need(restored.tobytes() == exact.tobytes(), 'Fresh closure scratch did not restore exact new source')
    d.qpos[:6] = arm
    d.qvel[:6] = 0.0
    d.ctrl[:6] = arm
    mj.mj_forward(camera.model,d)
    result = preview_live_closure(guard, d, closure)
    return dict(result, role=label, arm_rad=arm, preserves_new_target_pose=True,
                synthetic_static_witness_not_dynamic_contact=True)


def verify_batches(args, model, checkpoint, out, schedule, np):
    refs = schedule['samples']
    offsets = list(range(0, len(refs) - 1, 3999))
    available = sorted(os.sched_getaffinity(0))
    maximum_workers = min(args.jobs, len(available), 8)
    need(maximum_workers >= 1, 'No legal FCL CPU budget')

    def verify(offset):
        directory = f'FCL{offset//3999+1:02}'
        batch = out / directory
        batch.mkdir()
        verifier = Native(args, model, checkpoint, batch)
        samples = refs[offset:offset+4000]
        count, receipts = verify_references(np, verifier, {'samples': samples})
        need(len(receipts) == 1 and count == len(samples), 'Discrete coverage query was not 1:1')
        orig = receipts[0]
        return dict(orig, directory=directory, first_reference_step=offset,
                    last_reference_step=offset+orig['last_reference_step'])

    with ThreadPoolExecutor(max_workers=maximum_workers) as pool:
        receipts = list(pool.map(verify, offsets))
    covers = {k for r in receipts for k in range(r['first_reference_step'],r['last_reference_step']+1)}
    need(covers == set(range(len(refs))), 'Reference roster lost a check')
    adjacent = zip(receipts,receipts[1:])
    need(all(a['last_reference_step']==b['first_reference_step'] for a,b in adjacent), 'Wrong shared endpoints')
    write(out/'exact_fcl_batch_budget.json', dict(available_cpu_ids=available,max_concurrent_native_fcl_workers=maximum_workers,
        inputs_immutable=True,threads_launch_native_processes_only=True,distinct_discrete_checks=len(covers),
        duplicate_overlap_checks=sum(r['rows'] for r in receipts)-len(covers),reference_period_s=DT,
        original_library_and_collision_predicate=True))
    return len(covers), receipts


def run(args, out):
    need(os.environ.get('INTEGRATED_SANDBOX') == '1', 'ORIGINAL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL'] = 'disable'
    sys.path[:0] = [str(REUSE/'.runtime/mujoco-3.2.3'),str(REUSE/'src/alicia_flexible_grasp_supervisor/src')]
    import mujoco as mj
    import numpy as np
    from simulation_validation.research_carton_contact_regions import CartonContactGuard, preview_live_closure as live_closure
    from simulation_validation.trajectory_component import motion_contact_failure

    checkpoint = ROOT/'evidence/observed_start.json'
    model = ROOT/'models/frozen_scene/model.xml'
    source = read(checkpoint)
    cfg = read(args.config)
    design = read(args.design)
    need(source['is_independent_source_group'] is True and source['run_id'].startswith(ROOT.name) and
         source['source_group_id'].startswith(ROOT.name) and
         source['state_spec'] == int(mj.mjtState.mjSTATE_INTEGRATION) and len(source['state']) == 146 and
         source['state'][0] == source['simulation_time_s'] and source['source_step'] >= 0 and
         round(source['simulation_time_s']/DT) == source['source_step'] and
         source['ctrl'][-2:] == [-.025,.025], 'Fresh source dimensions, clock or two-finger caps differ')
    need(sha(checkpoint) == design['source_sha256'] and sha(model) == source['model_sha256'] == design['model_sha256'] == MODEL,
         'Frozen scene model or fresh integration state mismatch')
    need(design['candidate_count'] == 1 and len(design['candidates']) == 1 and design['candidates'][0]['id'] == 'C01',
         'Exactly one preregistered observation and C01 route allowed')
    pose = bind_file(design['camera_condition'])
    fields = bind_file(design['contact_regions'])
    prior = bind_file(design['closure_parameters_source'])
    archived_source = bind_file(design['historical_measured_pose'])
    closure = read(prior)
    candidate = design['candidates'][0]
    high, goal = candidate['high_arm_rad'], candidate['grasp_arm_rad']
    need(goal == closure['approach_arm_final_rad'], 'Original closure goal changed')
    need(closure['initial_commanded_opening_m'] == .05 and
         closure['closing_steps'] == 1+math.ceil((.05-closure['minimum_commanded_opening_m'])/(DT*closure['closure_opening_speed_m_s'])),
         'Frozen bounded closure has different timing or aperture')

    preview = Preview(model, source)
    d, mj_model = preview.data, preview.model
    # Preview initialized only kinematics. Read actual, newly established support in the restored state.
    mj.mj_forward(mj_model,d)
    guard = CartonContactGuard(mj,np,mj_model,read(fields),source)
    initial, invalid = guard.classify(d,'initial_observe')
    support = [r for r in initial if r['target_support'] and r['efc_address'] >= 0 and
               r['normal_force_n'] > 0. and r['distance_m'] <= 0.]
    need(not invalid and not motion_contact_failure(initial) and bool(support), 'New initial support or collision guard failed')
    native_qpos = np.array([source['robot_named_qpos'][n] for n in [*NAMES,'left_finger','right_finger']])
    need(np.array_equal(d.qpos[:8],native_qpos) and np.array_equal(d.ctrl,source['ctrl']),
         'Fresh qpos or applied controller reference differs')
    geom = guard.target_geom
    world = {row['id']:row for row in source['world_objects']}
    geometry_contract = read(bind_file(design['fresh_fixed_geometry_provenance']))
    need(geometry_contract['allowed_pair']==['base_link','observed_support'] and
         all(world[k]==geometry_contract[k]['geometry'] for k in ('observed_support','carton_work_support')) and
         design['fixture_provenance_is_motion_permission'] is False,
         'Fresh native mounted scene disagrees with issued fixed-geometry provenance')
    for key in ('fixture_authoring','fixture_assembly_isolation'):
        bind_file(design[key])
    target = world['diagnostic_target']
    transform = np.asarray(target['transform'],dtype=float).reshape(4,4)
    need(np.array_equal(2.*mj_model.geom_size[geom],target['size']) and
         np.array_equal(d.geom_xpos[geom],transform[:3,3]) and
         np.array_equal(d.geom_xmat[geom].reshape(3,3),transform[:3,:3]),
         'Native target geometry is not the new measured MuJoCo pose')

    nominal = witness(mj,np,preview,source,guard,closure,goal,
                      'fresh_carton_with_original_C01_commanded_pose',live_closure)
    former_arm = read(archived_source)['pregrasp_actual_arm_rad']
    measured = witness(mj,np,preview,source,guard,closure,former_arm,
                       'historical_arrival_arm_only_as_fresh_scene_zero_step_geometry_probe',live_closure)
    # The original static admission requested right finite-pad evidence and the exact inherited minimum travel.
    def legal(x):
        return (x['status']=='PASS' and x['live_qpos_unchanged'] and x['new_mj_steps']==0 and
                {r['finger_side'] for r in x['active_finite_pad_contacts']}=={'right'} and
                all(r['outward_normal_body'][2] < -.99 for r in x['active_finite_pad_contacts']))
    gref = write(out/'independent_static_closure_witness.json', dict(
        status='PASS' if legal(nominal) and legal(measured) else 'BLOCKED',
        new_source=ref(checkpoint), model=ref(model), original_contact_regions=ref(fields),
        initial_active_support=support, initial_actual_fingers_m=d.qpos[6:8].tolist(),
        new_target_pose=target, nominal_static=nominal, measured_prior_arm_only_static=measured,
        physics_steps=0, actual_control_writes=0, inference_calls=0))
    need(legal(nominal) and legal(measured), 'Bounded frozen closure did not yield the original allowed right-pad witness')

    scope = dict(scenario='SIM_VT_M3_REAPPEAR_01', source_sha256=sha(checkpoint),model_sha256=sha(model),
       source_step=source['source_step'], source_time_s=source['simulation_time_s'], source_group_id=source['source_group_id'],
       initialization_group_id=source.get('initialization_group_id',source['source_group_id']),
       source_run_id=source['run_id'], candidate_protocol_sha256=sha(args.design),
       candidate_geometry_sha256=sha(gref), camera_condition_sha256=sha(pose), native_binary_sha256=sha(args.native),
       physics_steps=0,control_writes=0,hardware_connected=False,selection_did_not_use_inference=True)
    native = Native(args,model,checkpoint,out)
    actual = native.request('actual_source','check')
    need(ispass(actual['start_valid']) and ispass(actual['valid']), 'New source failed original eight-DOF FCL check')
    need(np.asarray([float(actual['actual_start_readback'][n]) for n in [*NAMES,'left_finger','right_finger']],dtype=np.float64).tobytes()
         == native_qpos.astype(np.float64).tobytes(), 'Native readback differs from exact fresh eight-DOF state')
    options = dict(planning_time_sec=design['solver_wall_s'], velocity_scaling=design['native_velocity_scaling'],
                   acceleration_scaling=design['native_acceleration_scaling'])
    geo_design=read(bind_file(design['reappearance_design']))
    need(geo_design['source_sha256']==sha(checkpoint) and not geo_design['poses_selected_using_detector'],
         'Excursion geometry pre-registration does not bind this state')
    projector=Projector(mj,np,mj_model,model)
    candidate,roster=choose(preview,projector,geo_design)
    chosen=write(out/'preregistered_excursion.json',dict(status='GEOMETRY_SELECTED' if candidate else 'GEOMETRY_BLOCKED',
          selection=candidate,candidates=roster,geometry_config=design['reappearance_design'],no_inference=True))
    need(candidate is not None,'No geometric out-of-frame path met the registered margin')
    observed=source['qpos'][:6]
    leave_raw=native.request('workstation_exit_fov','plan',goal=candidate['q'],**options)
    back_raw=native.request('workstation_return_fov','plan_post_anchor',anchor_start=candidate['q'],goal=observed,**options)
    leave=normalize_trajectory(leave_raw)
    back=normalize_trajectory(back_raw)
    first_raw = native.request('C01_to_high','plan_post_anchor',anchor_start=observed,goal=high,**options)
    first = normalize_trajectory(first_raw)
    second_raw = native.request('C01_to_grasp','plan_post_anchor',anchor_start=high,goal=goal,**options)
    second = normalize_trajectory(second_raw)
    experiment=dict(leave=leave,**{'return':back},outside_hold_s=geo_design['outside_hold_s'],reentry_hold_s=geo_design['reentry_hold_s'])
    schedule = format_sections(np,{'outbound':stitch(first,second,high),'excursion':experiment},{'goal_rad':goal},source,cfg,design)
    # Original numerical interpolation and cap checks are unchanged. Only the provenance header is new.
    schedule.update(source_step=source['source_step'], continuation_of=source['run_id'])
    need(schedule['source_group_id']==source['source_group_id'] and schedule['source_time_s']==source['simulation_time_s'] and
         schedule['samples'][0]['arm_position_rad']==source['ctrl'][:6] and
         schedule['samples'][-1]['arm_position_rad']==goal and schedule['fixed_finger_ctrl_m']==[-.025,.025],
         'Fresh endpoint references or provenance differ')
    pathref = write(out/'native_trajectory.json',dict(joint_names=NAMES,components={'leave':leave,'return':back,'to_high':first,'to_grasp':second},
        method='Native RRTConnect/FCL/IPTP, stopped C01 intermediate, same frozen grasp goal', actual_source_sha=sha(checkpoint),
        dense_checked_count={name:int(row['dense_postcheck_count']) for name,row in [('leave',leave_raw),('return',back_raw),('to_high',first_raw),('to_grasp',second_raw)]},
        **options))
    rref = write(out/'reference_trajectory.json',schedule)
    fk=[]
    intervals=schedule['stage_intervals']
    for sample in schedule['samples']:
        preview.pose(sample['arm_position_rad'])
        fk.append(dict(step=sample['step'],source_step=source['source_step']+sample['step'],phase=sample['phase'],
                       elapsed_simulation_s=sample['elapsed_simulation_s'],**projector.sample(preview.data)))
    def stage(name):
        i=intervals[name]
        return fk[i['start_step']:i['end_exclusive_step']]
    hold=stage('out_of_frame_hold')
    returned=stage('reentry_observe')
    need({'PARTIALLY_OUT_OF_FRAME'} <= {e['geometry_state'] for e in stage('exit_fov')} and
         all(e['geometry_state']=='FULLY_OUT_OF_FRAME' and e['exterior_gap_px']>=geo_design['endpoint_exterior_margin_px'] for e in hold) and
         all(e['geometry_state']=='FULLY_IN_FRAME' for e in returned) and
         'PARTIALLY_OUT_OF_FRAME' in {e['geometry_state'] for e in stage('return_fov')}, 'Native references omit frozen geometry sequence')
    marker=write(out/'reappearance_gate.json',dict(status='REFERENCE_GEOMETRY_SEQUENCE_PASS',source_sha256=sha(checkpoint),
      reference_sha256=sha(rref),reference_selection=ref(chosen),
      outside_evidence_first=hold[-round(geo_design['outside_evidence_tail_s']/DT)]['step'],
      outside_evidence_end_exclusive=hold[-1]['step']+1,
      reentry_anchor_first=returned[0]['step'],continue_approach_step=intervals['outbound']['start_step'],
      min_outside_exposures=geo_design['min_outside_exposures'],
      min_post_anchor_m3_updates=geo_design['min_post_anchor_m3_updates'],
      use_ground_truth_in_runtime=False,force_quality_state=False))
    fkref = write(out/'reference_camera_fk.json',dict(reference_identity=scope,samples=fk,
        method='static FK from new measured source with immutable mounted camera, no inference'))
    count, receipts = verify_batches(args,model,checkpoint,out,schedule,np)
    plan = write(out/'scenario_plan.json',dict(**scope,selected_candidate='C01',
                 candidate_dispositions=[dict(id='C01',status='PASS')],phase_intervals=schedule['stage_intervals'],
                 planned_steps=schedule['steps'],target_arm_rad=goal,closure_probe=ref(gref),
                 retimed_duration_s=schedule['duration_s'],used_for_online_vision=False))
    native_admission = write(out/'native_admission.json',dict(**scope,status='PASS',chosen_candidate='C01',
        reappearance_gate=ref(marker),
        reference_sha256=sha(rref),scenario_plan_sha256=sha(plan),path_sha256=sha(pathref),reference_camera_fk_sha256=sha(fkref),
        checked_reference_count=count,original_native_planned=True,original_native_retimed=True,
        post_transition_dense_fcl_pass=True,all_reference_fcl_valid=True,
        native_trajectory_duration_s=sum(t[-1]['time_from_start_sec'] for t in (leave,back,first,second)),
        budget_steps=schedule['steps'],duration_s=schedule['duration_s'],
        min_world_distance_m=min(r['min_world_distance_m'] for r in receipts),
        min_self_distance_m=min(r['min_self_distance_m'] for r in receipts),
        original_native_dense_rad=.005,exact_reference_grid_s=DT,
        collision_scope='discrete MoveIt/FCL checks with measured camera and unchanged scene ACM',
        fixed_fixture_scope='only inherited base_link / observed_support mounting entry in original ACM',
        references_verified_batches=receipts,
        native_request_result_sha256={p.name:sha(p) for kind in ('*_request.json','*_result.json') for p in out.glob(kind)},
        actual_observed_finger_positions_m=source['qpos'][6:8],control_finger_reference_m=source['ctrl'][6:8]))
    closure.update(source_sha256=sha(checkpoint),reference_sha256=sha(rref),original_native_admission=ref(native_admission),
       source_step=source['source_step'],source_time_s=source['simulation_time_s'],source_group_id=source['source_group_id'],
       original_parameter_reference=design['closure_parameters_source'],
       offline_static_evidence=ref(gref), source_phase_hold_s=schedule['stage_intervals']['terminal_hold']['scaled_duration_s'],
       nominal_exact_arm_first_right_contact=nominal, archived_measured_arm_replay_first_right_contact=measured,
       archived_measured_arm_source=design['historical_measured_pose'],
       static_qualification_scope='Both probes use the fresh settled carton geometry and actual source open fingers in private zero-step MjData. Historical arm pose is geometric only. Original on-arrival live guard still required.')
    write(out/'closure_admission.json',closure)
    return native_admission


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','native','config','design'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--jobs',type=int,required=True)
    args=p.parse_args()
    need(ROOT==args.root.resolve(strict=True),'Fresh planner local root binding differs')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:
        path=run(args,out)
    except Exception as e:
        write(out/'native_planner_failure.json',dict(status='BLOCKED',reason=str(e),failure_type=type(e).__name__,
            physics_steps=0,actual_control_writes=0,new_detector_calls=0,hardware_connected=False))
        raise
    print(path,flush=True)


if __name__ == '__main__':
    main()
