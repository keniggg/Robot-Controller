"""Use archived MoveIt/FCL to qualify one new observation reference before physics."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parent))

from pilot01_readonly import CONF, DT, EPOCH, NAMES, REUSE, Native, Preview, ispass, need, normalize_trajectory, sha, write
from select_trajectory_stimuli import projection


def format_sections(np, original, stages, source, config, protocol):
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial, _polynomial_bounds
    old=source['ctrl'][:6]
    observed=source['qpos'][:6]
    goal=stages['goal_rad']
    zero=[0.]*6
    parameters=config['parameters']
    velocity=np.array([min(config['joint_limits'][name]['max_velocity'],parameters.get(
        '/robot/strict_execution_joint_velocity_limits_rad_s/'+name,
        parameters['/robot/strict_execution_max_joint_velocity_rad_s'])) for name in NAMES])
    acceleration=np.array([config['joint_limits'][name]['max_acceleration'] for name in NAMES])
    need(velocity.tolist()==protocol['discrete_limits'],'Frozen strict velocity caps differ')
    samples=[]
    intervals=[]
    components={}
    def motion_samples(label, phase, pieces):
        detail=[]
        for duration, a,b in pieces:
            c=segment_coefficients(a,b,duration,6)
            dv=c[:,1:]*np.arange(1,6)/duration
            da=dv[:,1:]*np.arange(1,5)/duration
            v=np.zeros(6)
            accel=np.zeros(6)
            for k in range(32):
                lo,hi=k/32,(k+1)/32
                vl,vu=_polynomial_bounds(dv,lo,hi)
                al,au=_polynomial_bounds(da,lo,hi)
                v=np.maximum(v,np.maximum(abs(vl),abs(vu)))
                accel=np.maximum(accel,np.maximum(abs(al),abs(au)))
            detail.append((duration,c,dv,da,v,accel))
        scale=max([1.]+[float(max(row[4]/velocity)) for row in detail]+
                  [math.sqrt(float(max(row[5]/acceleration))) for row in detail])
        if scale>1.:
            scale*=1.002
        base=sum(row[0] for row in detail)
        steps=math.ceil(base*scale/DT-1e-11)
        scale=max(scale,steps*DT/base)
        need(label!='bridge' or steps==250,'Frozen .500 s continuous bridge failed strict bounds')
        start=len(samples)
        components[label]=dict(start_step=start,end_exclusive_step=start+steps,
                               unscaled_duration_s=base,scaled_duration_s=steps*DT,time_scale=scale)
        detail_start=0.
        piece_index=0
        for i in range(steps):
            t=i*DT/scale
            duration,c,dv,da,v,accel=detail[piece_index]
            while t>=detail_start+duration and piece_index<len(detail)-1:
                detail_start+=duration
                piece_index+=1
                duration,c,dv,da,v,accel=detail[piece_index]
            x=np.clip((t-detail_start)/duration,0.,1.)
            write_sample(phase,_polynomial(c,x).tolist(),(_polynomial(dv,x)/scale).tolist(),
                         (_polynomial(da,x)/scale**2).tolist())
        offset=start*DT
        for duration,c,dv,da,v,accel in detail:
            next_offset=offset+duration*scale
            intervals.append(dict(kind=label,phase=phase,lo_s=offset,hi_s=next_offset,
                                  coefficients=c.tolist(),velocity_bound_rad_s=(v/scale).tolist(),
                                  acceleration_bound_rad_s2=(accel/scale**2).tolist()))
            offset=next_offset

    def write_sample(phase,q,v,a):
        k=len(samples)
        samples.append(dict(step=k,phase=phase,elapsed_simulation_s=k*DT,arm_position_rad=q,
                            arm_velocity_rad_s=v,arm_acceleration_rad_s2=a))

    def stationary(q, seconds, label, phase):
        count=int(round(seconds/DT))
        start=len(samples)
        for _ in range(count):
            write_sample(phase,q,zero,zero)
        components[label]=dict(start_step=start,end_exclusive_step=len(samples),scaled_duration_s=count*DT)

    def node(q, v=None, a=None):
        return SimpleNamespace(positions=q,velocities=zero if v is None else v,accelerations=zero if a is None else a)

    def native_pieces(states):
        pieces=[]
        for i,(a,b) in enumerate(zip(states,states[1:])):
            a_node=node(a['positions'],a['velocities'],a['accelerations']) if i else node(a['positions'])
            b_node=node(b['positions'],b['velocities'],b['accelerations']) if i<len(states)-2 else node(b['positions'])
            pieces.append((b['time_from_start_sec']-a['time_from_start_sec'],a_node,b_node))
        return pieces

    stationary(old,protocol['initial_observe_s'],'initial_observe','initial_observe')
    motion_samples('bridge','transition',[(protocol['temporal_bridge_s'],node(old),node(observed))])
    transition=len(samples)
    move=original['outbound']
    need(move[0]['positions']==observed and move[-1]['positions']==goal,'Original outbound solver endpoints differ')
    motion_samples('outbound','motion',native_pieces(move))
    hold_begin=len(samples)
    terminal_q=goal
    if 'return' in original:
        back=original['return']
        need(back[0]['positions']==goal and back[-1]['positions']==observed,'Original return solver endpoints differ')
        stationary(goal,protocol['boundary_observe_s'],'boundary_hold','motion')
        motion_samples('return','motion',native_pieces(back))
        terminal_q=observed
    terminal=len(samples)
    stationary(terminal_q,protocol['terminal_hold_s'],'terminal_hold','terminal_hold')
    write_sample('terminal_hold',terminal_q,zero,zero)
    end=len(samples)-1
    need(0<transition<hold_begin<=terminal<end<=protocol['steps_ceiling'],'New schedule size out of bounded scope')
    matrix=np.asarray([r['arm_position_rad'] for r in samples])
    # Direct comparison also protects decimal conversion at the bridge endpoint.
    need(matrix[0].tobytes()==np.asarray(old).tobytes() and
         matrix[transition].tobytes()==np.asarray(observed).tobytes(),'Reference continuity lost at handoff')
    need(np.all(abs(np.diff(matrix,axis=0))/DT<=velocity+1e-8) and
         np.all(abs(np.diff(matrix,n=2,axis=0))/DT**2<=acceleration+1e-6),'2 ms reference finite difference bound exceeded')
    return dict(schema=1,source_group_id=source['source_group_id'],continuation_of=EPOCH,
        dt_s=DT,steps=end,source_step=228,source_time_s=source['simulation_time_s'],samples=samples,joint_names=NAMES,
        fixed_finger_ctrl_m=source['ctrl'][6:],duration_s=end*DT,
        limits=dict(arm_velocity_rad_s=velocity.tolist(),arm_acceleration_rad_s2=acceleration.tolist()),
        checkpoints=dict(transition_end=transition,motion_mid=(transition+terminal)//2,end=end),
        phase_boundaries=dict(initial_observe_end=components['initial_observe']['end_exclusive_step'],
                              transition_end=transition,motion_end=terminal,terminal_hold_begin=terminal,end=end),
        trajectory_segments=intervals,stage_intervals=components,
        endpoint_derivatives='zero dq and ddq at bridge and each waypoint-sequence endpoint',
        native_retiming_untouched_archive='native_trajectory.json')


def build_fk(camera, schedule, protocol, scenario):
    steps=schedule['samples']
    trace=[]
    for s in steps:
        view=projection(camera,s['arm_position_rad'])
        need(view['range_ok'] and view['center_in_image'] and
             view['radial_toward_m']<=protocol['no_camera_approach_beyond_m'],
             'REFERENCE_OUT_OF_SCOPE_CENTER_DEPTH_OR_RADIAL_APPROACH')
        trace.append(dict(step=s['step'],source_step=228+s['step'],
                          elapsed_simulation_s=s['elapsed_simulation_s'],phase=s['phase'],**view))
    stages=schedule['stage_intervals']
    if scenario=='N1':
        need(all(not t['frustum_clips_box'] for t in trace),'N1 reference has unexpected field clipping')
        gap_marker=(stages['outbound']['start_step']+stages['outbound']['end_exclusive_step'])//2
        reentry=return_begin=None
    else:
        b=stages['boundary_hold']
        width,height=camera.k[-2:]
        for i in range(b['start_step'],b['end_exclusive_step']):
            lo,low,hi,high=trace[i]['projected_box_uvuv']
            intended=(hi>width-1 and 0<low<high<height-1) if scenario=='N2' else (high>height-1 and 0<lo<hi<width-1)
            need(intended and trace[i]['frustum_clips_box'],'Boundary hold does not create predeclared partial crop')
        return_begin=stages['return']['start_step']
        next_full=[one['step'] for one in trace[return_begin:] if not one['frustum_clips_box']]
        need(next_full,'Return has no reference re-entry')
        reentry=next_full[0]
        need(all(not one['frustum_clips_box'] for one in trace[reentry:]),'Reference recropped after re-entry')
        gap_marker=reentry
    half_gap=int(round(protocol['assumed_delivery_gap_s']/DT/2))
    gap_start=gap_marker-half_gap
    gap_end=gap_marker+half_gap
    need(stages['initial_observe']['end_exclusive_step']<gap_start<gap_marker<gap_end<=schedule['steps'],
         'Fixed placed detector gap exceeds safe available recording interval')
    return trace,dict(reference_reveal_marker_method='nominal static FK; no detector, tracking or Q1 used',
        return_begin_source_step=None if return_begin is None else return_begin+228,
        planned_boundary_hold_begin_source_step=None if scenario=='N1' else stages['boundary_hold']['start_step']+228,
        nominal_first_full_reveal_source_step=None if reentry is None else reentry+228,
        delivery_gap_source_step_start=gap_start+228,delivery_gap_source_step_end_exclusive=gap_end+228,
        delivery_gap_marker_source_step=gap_marker+228,delivery_gap_steps=gap_end-gap_start,
        detector_delivery_gap_branch='assumed_detector_delivery_gap',
        interval='left-inclusive, right-exclusive; discard covered detector results; no backfill')


def verify_references(np, native, schedule):
    references=[row['arm_position_rad'] for row in schedule['samples']]
    offset=0
    checked=0
    receipts=[]
    # Native verifier limits a single exact reference request to 5001 entries.
    # Share the prior endpoint across chunks and count each position exactly once.
    while offset<len(references)-1:
        batch=references[offset:offset+4000]
        key=f'verify_exact_reference_{len(receipts)+1:02}'
        actual=native.request(key,'verify_references',reference_positions=batch)
        rows=actual['reference_checks']
        need(ispass(actual['verified']) and len(rows)==len(batch)==int(actual['reference_count']),
             f'Original exact-reference FCL rejected batch beginning at {offset}')
        for i,(given,wanted) in enumerate(zip(rows,batch)):
            need(ispass(given['valid']) and int(given['step'])==i and
                 np.asarray(given['positions'],dtype=np.float64).tobytes()==np.asarray(wanted,dtype=np.float64).tobytes(),
                 'Native exact reference receipt mismatch')
        receipts.append(dict(name=key,first_reference_step=offset,last_reference_step=offset+len(batch)-1,
            rows=len(batch),request_sha256=sha(native.out/(key+'_request.json')),
            result_sha256=sha(native.out/(key+'_result.json')),min_world_distance_m=float(actual['min_world_distance_m']),
            min_self_distance_m=float(actual['min_self_distance_m'])))
        checked+=len(batch)-int(offset>0)
        offset+=len(batch)-1
    need(checked==len(references),'Native check omitted exact samples')
    return checked,receipts


def main(args):
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','ORIGINAL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL']='disable'
    sys.path[:0]=[str(REUSE/'.runtime/mujoco-3.2.3'),str(REUSE/'src/alicia_flexible_grasp_supervisor/src')]
    import numpy as np
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    source_file=args.root/'evidence/observed_start.json'
    model=args.root/'models/frozen_scene/model.xml'
    selected=json.loads(args.stimulus.read_bytes())
    protocol=json.loads(args.geometry_protocol.read_bytes())
    source=json.loads(source_file.read_bytes())
    need(selected['protocol_sha256']==sha(args.geometry_protocol) and
         selected['source_sha256']==sha(source_file)==protocol['source_sha256'] and
         selected['model_sha256']==sha(model)==protocol['model_sha256'] and
         source['source_step']==228 and source['simulation_time_s']==.45600000000000035,'Frozen model/source mismatch')
    proposal=selected['cases'][args.scenario]
    applied=json.loads(args.budget_amendment.read_bytes())
    need(args.scenario=='N2' and applied['status']=='N2_STORAGE_ONLY_REFERENCE_CAP_AMENDMENT' and
         applied['model_sha256']==sha(model) and applied['source_sha256']==sha(source_file) and
         applied['stimulus_sha256']==sha(args.stimulus) and applied['original_protocol_sha256']==sha(args.geometry_protocol) and
         applied['initial_receipt_sha256']==sha(args.sealed_native/'native_admission.json') and
         applied['old_steps_ceiling']==protocol['steps_ceiling']==9000 and applied['new_steps_ceiling']==9500 and
         applied['native_planning_requests_allowed']==0 and
         applied['original_control_speed_and_commands_preserved'] is True and
         applied['physics_started_before_amendment'] is False,
         'Frozen original N2 planning scope changed')
    protocol['steps_ceiling']=applied['new_steps_ceiling']
    native=Native(args,model,source_file,out)
    camera=Preview(model,source)
    basic=dict(scenario=args.scenario, source_sha256=sha(source_file),model_sha256=sha(model),
               source_step=source['source_step'],source_time_s=source['simulation_time_s'],physics_steps=0,
               control_writes=0,frozen_stimulus_sha256=sha(args.stimulus),geometry_protocol_sha256=sha(args.geometry_protocol),
               selected_goal_rad=proposal['goal_rad'],selected_delta_rad=proposal['delta_rad'],
               selection_did_not_use_inference=True,native_binary_sha256=sha(args.native),
               sealed_original_native_routes=True,new_native_solver_calls=0,
               original_native_receipt_sha256=applied['initial_receipt_sha256'],
               reference_storage_cap_amendment_sha256=sha(args.budget_amendment))
    try:
        requested={}
        for name,kind in (('actual_source','check'),('outbound','plan'),('return','plan_post_anchor')):
            old_request=args.sealed_native/(name+'_request.json')
            old_result=args.sealed_native/(name+'_result.json')
            query=json.loads(old_request.read_bytes())
            original_result=json.loads(old_result.read_bytes())
            expected=applied['sealed_query_sha256'][name]
            need(query['source_sha256']==sha(source_file) and query['operation']==kind and
                 sha(old_request)==expected['request_sha256'] and sha(old_result)==expected['result_sha256'] and
                 original_result['source_sha256']==sha(source_file) and original_result['mujoco_model_sha256']==sha(model),
                 'Unavailable unchanged sealed native source/query')
            if name!='actual_source':
                need(query['planning_time_sec']==protocol['solver_wall_s'] and
                     query['velocity_scaling']==protocol['native_velocity_scaling'] and
                     query['acceleration_scaling']==protocol['native_acceleration_scaling'] and
                     query['goal']==(proposal['goal_rad'] if name=='outbound' else source['qpos'][:6]),
                     'Sealed solver inputs differ from preregistration')
            if name=='return':
                need(query['anchor_start']==proposal['goal_rad'],'Sealed return source differs from outbound terminal')
            for old in (old_request,old_result):
                with (out/old.name).open('xb') as handle:
                    handle.write(old.read_bytes())
            requested[name]=original_result
        source_check=requested.pop('actual_source')
        need(ispass(source_check['start_valid']) and ispass(source_check['valid']),'Sealed real observed 8-DOF source failed')
        planned={name:normalize_trajectory(requested[name]) for name in ('outbound','return')}
        options=dict(velocity_scaling=protocol['native_velocity_scaling'],acceleration_scaling=protocol['native_acceleration_scaling'])
        schedule=format_sections(np,planned,proposal,source,json.loads(args.config.read_bytes()),protocol)
        need(schedule['steps']==applied['expected_steps']==9220,'Preapproved same native reference length differs')
        trace,gap=build_fk(camera,schedule,protocol,args.scenario)
        native_path=write(out/'native_trajectory.json',dict(scenario=args.scenario,joint_names=NAMES,components=planned,
            algorithm='original MoveIt OMPL RRTConnect and IPTP',
            original_native_dense_rad=.005, original_native_planning_velocity_scaling=options['velocity_scaling'],
            original_native_planning_acceleration_scaling=options['acceleration_scaling'],
            dense_checks={label:int(r['dense_postcheck_count']) for label,r in requested.items()}))
        fork=write(out/'reference_camera_fk.json',dict(scenario=args.scenario,samples=trace,model_sha256=sha(model),
            source_sha256=sha(source_file),method='zero-integration offline static FK from original optics and target OBB, no images',
            camera_name='unknown_rgbd',nominal_intrinsics=camera.k,physical_steps=0))
        reference=write(out/'reference_trajectory.json',schedule)
        plan=write(out/'scenario_plan.json',dict(**basic,**gap,reference_sha256=sha(reference),planned_steps=schedule['steps'],
            phase_intervals=schedule['stage_intervals'],planned_travel_cap_m=protocol['no_camera_approach_beyond_m'],
            terminal_hold_s=protocol['terminal_hold_s'],retimed_duration_s=schedule['duration_s'],
            used_for_online_vision=False))
        count,batches=verify_references(np,native,schedule)
        receipt=dict(status='PASS',**basic,reference_sha256=sha(reference),scenario_plan_sha256=sha(plan),
            path_sha256=sha(native_path),reference_camera_fk_sha256=sha(fork),checked_reference_count=count,
            original_native_planned=True,original_native_retimed=True,post_transition_dense_fcl_pass=True,all_reference_fcl_valid=True,
            native_trajectory_duration_s=sum(samples[-1]['time_from_start_sec'] for samples in planned.values()),
            budget_steps=schedule['steps'],duration_s=schedule['duration_s'],
            min_world_distance_m=min(r['min_world_distance_m'] for r in batches),min_self_distance_m=min(r['min_self_distance_m'] for r in batches),
            original_native_dense_rad=.005,exact_reference_grid_s=DT,collision_scope='discrete checks, no continuous collision claim',
            fixed_fixture_scope='only original exact base_link / observed_support pair',
            branch_phase_evidence=gap,references_verified_batches=batches,
            source_and_segment_result_sha256={name:sha(out/(name+'_result.json')) for name in ('actual_source',*planned)},
            actual_observed_finger_positions_m=source['qpos'][6:8],control_finger_reference_m=source['ctrl'][6:8])
    except (ValueError,KeyError,StopIteration,subprocess.TimeoutExpired) as error:
        receipt=dict(status='BLOCKED',**basic,reason=str(error))
    write(out/'native_admission.json',receipt)
    print(json.dumps(receipt,indent=2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','native','stimulus','geometry-protocol','sealed-native','budget-amendment'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--config',type=Path,default=CONF)
    parser.add_argument('--scenario',choices=('N1','N2','N3'),required=True)
    main(parser.parse_args())
