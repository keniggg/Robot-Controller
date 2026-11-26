"""Read-only, standard-library audit joining native permits to raw executed states."""
import argparse
import ast
import hashlib
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

JOINTS = tuple(f'Joint{i}' for i in range(1,7)) + ('left_finger','right_finger')


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as file:
        for chunk in iter(lambda:file.read(1<<20),b''):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def bits(values):
    return struct.pack('<'+'d'*len(values),*map(float,values))


def require(test,message):
    if not test:
        raise ValueError(message)


def asset(root, pointer):
    candidate = root/pointer['path']
    require(root.resolve() in candidate.resolve().parents and sha(candidate)==pointer['sha256'],
            'Pinned internal asset changed '+pointer['path'])
    return candidate


def model_bounds(p):
    x = ET.parse(p).getroot()
    require(x.find('compiler').attrib['angle']=='radian','Unexpected model angle unit')
    joints = {a.get('name'):a for a in x.findall('.//worldbody//joint')}
    servo = {a.get('joint'):a for a in x.findall('actuator/position')}
    def interval(s):
        lo,hi=map(float,s.split())
        require(math.isfinite(lo) and math.isfinite(hi) and lo<hi, 'Bad model interval')
        return lo,hi
    require(all(servo[n].attrib['ctrllimited']=='true' and servo[n].attrib['forcelimited']=='true' for n in JOINTS),
            'Unbounded servo')
    return ([interval(joints[n].attrib['range']) for n in JOINTS],
            [interval(servo[n].attrib['ctrlrange']) for n in JOINTS],
            [interval(servo[n].attrib['forcerange']) for n in JOINTS])


def source_constants(root):
    """Read inherited runtime thresholds without importing any worker."""
    source = root/'source/worktree/simulation_validation/research_control_handoff.py'
    tree=ast.parse(source.read_bytes())
    found={}
    for node in tree.body:
        if isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name):
            key=node.targets[0].id
            if key in ('SUPPORT','GUARD_LIMITS'):
                require(isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name)
                        and node.value.func.id=='dict' and not node.value.args,'Invalid inherited limits')
                found[key]={k.arg:ast.literal_eval(k.value) for k in node.value.keywords}
    require(set(found)=={'SUPPORT','GUARD_LIMITS'},'Missing inherited limits')
    return found


def finite(samples):
    return all(math.isfinite(x) for x in samples)


def in_bounds(values,bounds,tolerance=0):
    return len(values)==len(bounds) and all(lo-tolerance<=v<=hi+tolerance for v,(lo,hi) in zip(values,bounds))


def check_native(root, scenario, p, design, reference_path, source_path, model_path):
    n=read(p)
    ref=read(reference_path)
    require(n['scenario']==scenario and n['status']=='PASS' and n['physics_steps']==0
            and n['reference_sha256']==sha(reference_path)
            and n['source_sha256']==sha(source_path) and n['model_sha256']==sha(model_path)
            and n['scenario_plan_sha256']==sha(design)
            and n['exact_reference_grid_s']==ref['dt_s']==.002, 'Native linkage mismatched')
    verified=set(); proof_rows=0
    for batch in n['references_verified_batches']:
        stem=batch['name']
        require(stem.startswith('verify_exact_reference_') and Path(stem).name==stem,
                'Unexpected native proof path')
        req=p.parent/(stem+'_request.json')
        out=p.parent/(stem+'_result.json')
        require(sha(req)==batch['request_sha256'] and sha(out)==batch['result_sha256'],
                'Native request or result digest changed')
        reqv=read(req)
        outv=read(out)
        require(reqv['operation']=='verify_references' and reqv['source_sha256']==n['source_sha256']
                and outv['verified']=='true' and outv['mujoco_model_sha256']==n['model_sha256'],
                'Wrong private native query result')
        qq=reqv['reference_positions']
        rows=outv['reference_checks']
        rr=range(batch['first_reference_step'],batch['last_reference_step']+1)
        require(len(qq)==len(rows)==len(rr)==batch['rows'],'Native references incomplete')
        for local, (global_index, row, request) in enumerate(zip(rr,rows,qq)):
            expected=bits(ref['samples'][global_index]['arm_position_rad'])
            require(row['valid']=='true' and int(row['step'])==local
                    and bits(row['positions'])==bits(request)==expected,'Native exact-reference rows differ')
            require(float(row['world_distance_m'])>0 and float(row['self_distance_m'])>0,
                    'Native discrete clearance missing')
            verified.add(global_index)
            proof_rows+=1
    require(verified==set(range(ref['steps']+1)) and len(verified)==n['checked_reference_count'],
            'Native exact-reference boundary coverage incomplete')
    return ref, proof_rows


def audit_trial(root, scenario, case, constants):
    if case['status']!='ADMITTED':
        return {'status':'BLOCKED_NATIVE'}
    policy_path=asset(root,case['policy'])
    cfg=read(policy_path)
    source_path=asset(root,cfg['source_snapshot'])
    model_path=asset(root,cfg['model'])
    native_path=asset(root,cfg['native_admission'])
    reference_path=asset(root,cfg['reference_trajectory'])
    design=asset(root,case['scenario_plan'])
    ref, native_proof_rows=check_native(root,scenario,native_path,design,reference_path,source_path,model_path)
    original=read(source_path)
    bounds,command_bounds,forces=model_bounds(model_path)
    guard=constants['GUARD_LIMITS']
    support_guard=constants['SUPPORT']
    eps=guard['limit_numeric_tolerance']
    steps=ref['steps']
    dt=ref['dt_s']
    rows=ref['samples']
    arm_speed=ref['limits']['arm_velocity_rad_s']
    arm_acc=ref['limits']['arm_acceleration_rad_s2']
    fingers=ref['fixed_finger_ctrl_m']
    require(bits(rows[0]['arm_position_rad']+fingers)==bits(original['ctrl']),
            'Reference 0 changes source command')
    require(steps+1==len(rows),'Frozen reference count differs')
    for i,x in enumerate(rows):
        require(x['step']==i and abs(x['elapsed_simulation_s']-i*dt)<1e-11 and
                in_bounds(x['arm_position_rad']+fingers,command_bounds),'Invalid reference ordering or command range')
        for values, limits, margin in ((x['arm_velocity_rad_s'],arm_speed,1e-8),(x['arm_acceleration_rad_s2'],arm_acc,1e-6)):
            require(finite(values) and all(abs(v)<=cap+margin for v,cap in zip(values,limits)),
                    'Recorded reference derivative exceeds frozen limit')
    point_values=[r['arm_position_rad'] for r in rows]
    for r0,r1 in zip(point_values,point_values[1:]):
        require(all(abs(a-b)<=(limit+1e-8)*dt for a,b,limit in zip(r0,r1,arm_speed)),'Sampled joint rate limit exceeded')
    for r0,r1,r2 in zip(point_values,point_values[1:],point_values[2:]):
        require(all(abs(a-2*b+c)<=(limit+1e-6)*dt*dt for a,b,c,limit in zip(r0,r1,r2,arm_acc)),
                'Sampled joint acceleration limit exceeded')
    planned={'planned_physics_steps':steps,'native_verified_boundaries':steps+1,
             'native_raw_proof_rows':native_proof_rows,'dt_s':dt,
             'frozen_reference_sha256':sha(reference_path),'model_sha256':sha(model_path),
             'source_snapshot_sha256':sha(source_path)}
    run=root/'runs'/scenario
    if not (run/'isolation_result.json').is_file():
        return {**planned,'status':'NO_SEALED_RUN_RECEIPT'}
    isolated=read(run/'isolation_result.json')
    clean=all(not isolated[k] for k in ('source_changed','import_violations','boundary_attempts'))
    require(clean and isolated['sandbox']['private_namespace_verified'] and not isolated['seccomp']['network_syscalls_permitted'],
            'Isolated boundary or source changes detected')
    result_path=run/'observation_result.json'
    if not result_path.is_file():
        return {**planned,'status':'NO_WORKER_RESULT','isolation_returncode':isolated['returncode']}
    result=read(result_path)
    snap=read(run/'start_snapshot.json')
    restore=read(run/'restore_verification.json')
    require(result['model_sha256']==sha(model_path) and result['commanded_references']['sha256']==sha(reference_path)
            and result['source_snapshot']['sha256']==sha(source_path)
            and result['policy']['sha256']==sha(policy_path) and result['source_step']==original['source_step']
            and result['source_time_s']==snap['simulation_time_s']==original['simulation_time_s']
            and not result['hardware_connected'] and result['original_worker_step_owner']
            and restore['exact_initial_import'] and restore['full_vector_exact_after_reapplication']
            and bits(snap['state'])==bits(original['state']) and bits(snap['ctrl'])==bits(original['ctrl']),
            'Runtime exact source restoration or frozen reference linkage differs')
    actual=result['real_mj_step_calls']
    writes=result['ctrl_write_calls']
    require(result['new_mj_steps']==actual and 0<=actual<=writes<=min(steps,actual+1),'Worker operation counts inconsistent')
    trace=run/'trajectory.jsonl'
    require(sha(trace)==result['trajectory']['sha256'],'Runtime trace digest changed')
    expected_active=0
    robot_target=0
    unexpected=0
    failed=[]
    witness=[]
    speeds=[0.]*6
    peak={
        'max_aperture_m':0.,'max_arm_tracking_error_rad':0.,'max_finger_tracking_error_m':0.,
        'max_target_displacement_m':0.,'max_target_orientation_rad':0.,'max_actual_camera_excursion_m':0.,
        'max_support_penetration_m':0.,'max_abs_force_by_channel':[0.]*8,
    }
    prior_ns=None
    old_x=None
    first_camera=None
    boundary_clocks={}
    with trace.open(encoding='utf-8') as stream:
        for j,l in enumerate(stream):
            x=json.loads(l)
            idx=max(j-1,0)
            current=rows[idx]
            if first_camera is None:first_camera=x['camera_world_pos_m']
            require(x['step']==j and x['source_step']==original['source_step']+j and x['applied_reference_index']==idx
                    and x['ctrl_writer_calls']==j and x['applied_reference']==current
                    and bits(x['ctrl'])==bits(current['arm_position_rad']+fingers)
                    and x['phase']==rows[j]['phase'] and abs(x['elapsed_simulation_s']-j*dt)<1e-9,
                    'Measured trace does not exactly follow its admitted command index at step '+str(j))
            require(x['simulation_time_s']==x['simulated_seconds'] and
                    (old_x is None or abs((x['simulation_time_s']-old_x['simulation_time_s'])-dt)<1e-12)
                    and (prior_ns is None or prior_ns<x['monotonic_ns']),'Actual trace causal clock mismatch')
            support=[p for p in x['support_contacts'] if p['active'] and p['efc_address']>=0 and p['support_force_up_n']>0]
            has_target=any('diagnostic_target' in (p['body1'],p['body2']) and not p['target_support']
                           and p['body1']!=p['body2'] for p in x['all_pairs'])
            require(bool(has_target)==x['actual_robot_target_contact'],'Target contact marker disagrees with pair trace')
            expected_active+=int(bool(support) and x['active_support'])
            robot_target+=int(has_target)
            unexpected+=len(x['unexpected_pairs'])
            require(finite(x['qpos']+x['qvel']+x['ctrl']),'Nonfinite archived trajectory')
            tests=(
                ('joint_limits',in_bounds(x['robot_qpos'],bounds)),
                ('actuator_ranges',in_bounds(x['ctrl'],command_bounds) and in_bounds(x['actuator_force'],forces,eps)),
                ('numerical',not any(x['warning_counts']) and not x.get('native_warnings_before_forward')),
                ('aperture',0<=x['opening_m']<=guard['max_aperture_m']+eps),
                ('speed',max(abs(y) for y in x['robot_qvel'][:6])<=guard['max_arm_speed_rad_s']),
                ('tracking',x['arm_tracking_error_rad']<=guard['max_arm_error_rad'] and
                 x['finger_tracking_error_m']<=guard['max_finger_error_m']),
                ('mimic',abs(x['mimic_residual_m'])<=guard['max_mimic_residual_m']),
                ('support',bool(support) and x['active_support'] and
                 x['position_displacement_m']<=support_guard['travel_m'] and
                 x['orientation_displacement_rad']<=support_guard['orientation_rad']),
                ('noncontact',not has_target and not x['unexpected_pairs']),
            )
            independently_failed=[k for k,test in tests if not test]
            if x['guard_failure']:
                require(x['runtime_guard_status']=='STOP','Worker guard failure not from STOP branch')
                failed.append({'step':j,'reason':x['guard_failure']})
            else:
                require(x['runtime_guard_status']=='PASS' and not independently_failed,
                        'Guard PASS conflicts with raw fields '+str((j,independently_failed)))
            if independently_failed:
                witness.append({'step':j,'checks':independently_failed})
            speeds=[max(old,abs(new)) for old,new in zip(speeds,x['robot_qvel'])]
            for metric,key in (('max_aperture_m','opening_m'),('max_arm_tracking_error_rad','arm_tracking_error_rad'),
                               ('max_finger_tracking_error_m','finger_tracking_error_m'),
                               ('max_target_displacement_m','position_displacement_m'),
                               ('max_target_orientation_rad','orientation_displacement_rad'),
                               ('max_support_penetration_m','support_penetration_m')):
                peak[metric]=max(peak[metric],x[key])
            peak['max_actual_camera_excursion_m']=max(peak['max_actual_camera_excursion_m'],
                                                        math.dist(first_camera,x['camera_world_pos_m']))
            peak['max_abs_force_by_channel']=[max(old,abs(new)) for old,new in zip(
                                                         peak['max_abs_force_by_channel'],x['actuator_force'])]
            boundary_clocks[x['source_step']]=x['simulation_time_s']
            old_x=x
            prior_ns=x['monotonic_ns']
    logged=old_x['step']+1 if old_x else 0
    require(1<=logged<=actual+1,'Unexpected archived boundary count')
    if actual:
        gate=read(run/'formal_first_anchor_gate.json')
        first=read(run/'first_actual_reference_write.json')
        frames_path=run/'vision/frames.jsonl'
        with frames_path.open(encoding='utf-8') as fp:
            exposure=json.loads(fp.readline())
        require(gate['status']==first['status']=='PASS' and gate['before_any_reference_or_step']
                and gate['ctrl_write_calls']==gate['real_mj_step_calls']==first['actual_mj_step_calls']==0
                and first['actual_ctrl_write_calls']==1 and gate['frame_uid']==exposure['frame_uid']
                and exposure['processing_completed_ns']<=first['monotonic_ns']
                and bits(first['ctrl_before'])==bits(first['ctrl_written'])==bits(original['ctrl']),
                'Formal anchor was not legally delivered before the first exact reference write')
    frames = run/'vision/frames.jsonl'
    last_source=last_complete=None
    frame_count=scheduled=anchors=0
    if frames.is_file():
        with frames.open(encoding='utf-8') as stream:
            for line in stream:
                exposure=json.loads(line)
                source_step=exposure['source_step']
                require(exposure['formal_run_exposure'] and exposure['sequence_phase']=='RUN'
                        and exposure['frame_uid']==result['run_id']+':RUN:'+str(frame_count)
                        and exposure['frame_id']==frame_count and source_step in boundary_clocks
                        and exposure['capture_model_sha256']==sha(model_path)
                        and exposure['source_time_s']==boundary_clocks[source_step]
                        and (last_source is None or last_source<source_step)
                        and (last_complete is None or last_complete<=exposure['capture_started_ns']),
                        'Formal exposure source identity or pre-delivery ordering mismatch')
                frame_count+=1
                scheduled+=int(exposure['detection_scheduled'])
                anchors+=int(exposure['accepted_detector_anchor'])
                last_source=source_step
                if exposure['consumer_completed']:
                    clock=tuple(exposure[k] for k in
                                ('capture_started_ns','capture_complete_ns','rgbd_persisted_ns','enqueue_ns'))
                    if exposure['detection_scheduled']:
                        clock+=(exposure['inference_started_ns'],exposure['inference_complete_ns'])
                    clock+=tuple(exposure[k] for k in ('published_ns','received_ns','used_ns','processing_completed_ns'))
                    require(clock==tuple(sorted(clock)) and exposure['delivery_step']==source_step
                            and exposure['delivery_time_s']==exposure['source_time_s']
                            and exposure['observation_age_at_use_sim_s']==0.
                            and exposure['decision_completed_before_simulation_resumes'],
                            'Delivered exposure violates sealed same-process causal timestamps')
                    last_complete=clock[-1]
    if result['complete_admitted_sequence']:
        require(frame_count==result['complete_visual_capture_calls'] and frame_count>0,
                'Completed worker exposure count mismatch')
        require(isolated['passed'] and logged==steps+1 and writes==actual==steps
                and result['terminal_source_step']==original['source_step']+steps
                and not failed and not witness and expected_active==logged and robot_target==0 and unexpected==0,
                'Completed worker receipt conflicts with archive')
    return {**planned,'status':'COMPLETE_ORIGINAL_GUARDS_PASS' if result['complete_admitted_sequence'] else 'PARTIAL_RAW_TRACE_VERIFIED',
            'worker_status':result['status'],'termination_reason':result['termination_reason'],
            'execution_receipt_sha256':sha(result_path), 'trajectory_sha256':sha(trace),
            'actual_mj_steps':actual,'ctrl_write_calls':writes,
            'formal_exposures':frame_count,'formal_detector_dispatches':scheduled,'formal_accepted_detector_anchors':anchors,
            'source_step_first':original['source_step'],'source_step_last':old_x['source_step'],
            'simulation_clock_start_s':original['simulation_time_s'],'simulation_clock_last_s':old_x['simulation_time_s'],
            'audited_physical_state_boundaries':logged,'active_support_boundaries':expected_active,
            'robot_carton_contact_boundaries':robot_target,'unexpected_pairs_total':unexpected,
            'worker_guard_failures':failed,'raw_guard_violation_witnesses':witness,
            'max_actual_arm_speed_rad_s_each':speeds,'max_actual_arm_speed_rad_s':max(speeds),
            'worker_max_arm_speed_rad_s':guard['max_arm_speed_rad_s'],
            'native_reference_arm_speed_limits_rad_s':arm_speed,
            **peak}


def audit(root, selected):
    protocol=read(root/'configs/experiment_protocol.json')
    guard_identity=read(root/'audit/worker_guard_identity.json')
    changed=root/'source/worktree/simulation_validation/research_observation_pilot.py'
    legacy=root/'source_snapshot/research_observation_pilot.py'
    require(guard_identity['guarded_control_loop_ast_exact'] and
            sha(changed)==guard_identity['new_worker_hash'] and sha(legacy)==guard_identity['old_worker_hash'],
            'Worker source does not match its guard-loop identity proof')
    def function_tree(path):
        nodes=(n for n in ast.walk(ast.parse(path.read_bytes())) if isinstance(n,ast.FunctionDef))
        return {n.name:ast.dump(n,include_attributes=False) for n in nodes}
    original_functions=function_tree(legacy)
    observed_functions=function_tree(changed)
    for name in guard_identity['unchanged_functions']:
        require(original_functions[name]==observed_functions[name],'Original guard function changed '+name)
    source_manifest=read(root/'audit/frozen_ancestor_inputs.json')
    for name, pointer in source_manifest.items():
        asset(root,{**pointer,'path':name})
    constants=source_constants(root)
    result={}
    for scenario in selected:
        result[scenario]=audit_trial(root,scenario,protocol['scenarios'][scenario],constants)
    return {'status':'NATIVE_TO_EXECUTION_ARCHIVE_READBACK_COMPLETE','scenarios':result,
            'proof_scope':'case-specific native FCL at discrete verified reference boundaries; raw runtime commands, simulated time, physical state and sampled contacts; no new simulation, no inference, no CCD',
            'original_guard_identity_receipt_sha256':sha(root/'audit/worker_guard_identity.json'),
            'local_ancestor_files_hash_verified':len(source_manifest),
            'all_cases_shared_parent':len({r.get('source_snapshot_sha256') for r in result.values() if 'source_snapshot_sha256' in r})==1,
            'new_independent_initializations':0,'new_physical_rollouts':sum(r.get('actual_mj_steps',0)>0 for r in result.values()),
            'actual_mj_steps_total':sum(r.get('actual_mj_steps',0) for r in result.values()),
            'ctrl_write_calls_total':sum(r.get('ctrl_write_calls',0) for r in result.values()),
            'formal_exposures_total':sum(r.get('formal_exposures',0) for r in result.values()),
            'overall_hardware_connected':False}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--scenario',choices=('N1','N2','N3'),action='append')
    args=parser.parse_args()
    print(json.dumps(audit(args.root.resolve(),args.scenario or ('N1','N2','N3')),indent=2))
