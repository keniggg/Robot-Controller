"""Independently reconcile sealed source, references, physical feedback and sensor steps."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def blob(seq):
    return struct.pack(f'<{len(seq)}d', *seq)


def check(rule, label):
    if not rule:
        raise ValueError(label)


def range_of(values):
    return [min(values),max(values)]


def pose_difference(a, b):
    p,q = a['camera_world_pos_m'], b['camera_world_pos_m']
    r,s = a['camera_world_rotation_3x3'], b['camera_world_rotation_3x3']
    cos = (sum(x*y for ar,br in zip(r,s) for x,y in zip(ar,br))-1.)/2.
    return {'translation_m': math.sqrt(sum((x-y)**2 for x,y in zip(p,q))),
            'rotation_rad': math.acos(max(-1.,min(1.,cos)))}


def audit(root):
    out=root/'raw/physical'
    source_path=root/'evidence/observed_start.json'
    source=read(source_path)
    refs_path=root/'plans/reference_trajectory.json'
    plan=read(refs_path)
    admission=read(root/'plans/native_admission.json')
    result=read(out/'observation_result.json')
    trace_path=out/'trajectory.jsonl'
    trace=rows(trace_path)
    initial=read(out/'start_snapshot.json')
    stamps=plan['samples']
    check(admission['reference_sha256']==sha(refs_path)==result['commanded_references']['sha256'],
          'unaligned reference lineage')
    check(admission['source_sha256']==sha(source_path)==result['source_snapshot']['sha256'] and
          result['trajectory']['sha256']==sha(trace_path),
          'unaligned source or trace hash')
    check(blob(initial['state'])==blob(source['state']) and len(initial['state'])==146,
          'loaded physics state differs from full archived vector')
    check(blob(initial['qpos'])==blob(source['qpos']) and blob(initial['qvel'])==blob(source['qvel']) and
          blob(initial['ctrl'])==blob(source['ctrl']) and initial['source_step']==228,
          'loaded physical channels differ from archived source')
    physical_count=result['new_mj_steps']
    stopped=not result['physical_component_completed']
    check(len(trace)==physical_count+1 or
          (stopped and len(trace)==physical_count and (out/'nonfinite_trigger.npz').exists()),
          'unknown missing true physics row')
    check(0<=physical_count<=len(stamps)-1<=5000 and result['real_mj_step_calls']==physical_count,
          'physical run exceeded planned bounds')
    check(result['ctrl_write_calls'] in (physical_count,physical_count+int(stopped)),
          'control writes and integrations disagree without a guard stop')
    if not stopped:
        check(physical_count==len(stamps)-1 and result['first_command_matches_last_applied'] and
              result['complete_admitted_sequence'] and result['vision_lockstep'], 'completion receipt mismatch')
    current_group=source['source_group_id']
    prior_ctrl=source['ctrl']
    changed=0
    for k,line in enumerate(trace):
        src=stamps[max(0,k-1)]
        check(line['step']==k and line['source_step']==228+k and
              abs(line['simulation_time_s']-source['simulation_time_s']-.002*k)<1e-10 and
              line['source_group_id']==current_group and not line['is_independent_source_group'] and
              line['phase']==stamps[k]['phase'], 'event identity or timing mismatch')
        check(blob(line['ctrl'])==blob(src['arm_position_rad']+source['ctrl'][-2:]) and
              line['applied_reference_index']==max(0,k-1) and line['applied_reference']==src,
              'physical row does not carry its exact admitted sample')
        changed += int(blob(line['ctrl'])!=blob(prior_ctrl))
        prior_ctrl=line['ctrl']
        if k:
            check(line['monotonic_ns']>trace[k-1]['monotonic_ns'],'non-monotone physical wall clock')
    if not stopped:
        check(changed==result['ctrl_values_changed'] and not result['finger_reference_changed'],
              'actual reference change counter mismatch')
        check(all(t['active_support'] and not t['actual_robot_target_contact'] and not t['guard_failure'] for t in trace),
              'claimed complete path has a support/collision gap')
    snap_labels={'start':0, **plan['checkpoints']}
    verified={}
    for label,index in snap_labels.items():
        p=out/(label+'_snapshot.json')
        if not p.exists():
            check(stopped and (index>=len(trace) or trace[index]['guard_failure']),'missing required checkpoint snapshot')
            continue
        snap=read(p)
        check(snap['step']==index and snap['source_step']==228+index and
              snap['simulation_time_s']==trace[index]['simulation_time_s'] and
              all(blob(snap[field])==blob(trace[index][field]) for field in ('qpos','qvel','ctrl')),
              'checkpoint differs from its measured physical feedback')
        verified[label]={'step':index, 'sha256':sha(p)}
    motion_begin=next(i for i,n in enumerate(stamps) if n['phase']=='motion')
    stationary_end=next(i for i,n in enumerate(stamps) if n['phase']=='transition')
    motion_end=next(i for i,n in enumerate(stamps) if n['phase']=='terminal_hold')
    camera_motion=None if len(trace)<=motion_begin else pose_difference(trace[min(len(trace)-1,motion_end)],trace[motion_begin])
    camera_initial=pose_difference(trace[min(len(trace)-1,stationary_end)],trace[0])
    visual_trace=out/'vision/frames.jsonl'
    frame_rows=rows(visual_trace) if visual_trace.exists() else []
    for index,frame in enumerate(frame_rows):
        k=frame['source_step']-228
        # 15 Hz actual sample at the first 2ms boundary at or after each sample.
        check(k==(index*1_000_000+29999)//30000 and frame['frame_id']==index and
              abs(frame['source_time_s']-trace[k]['simulation_time_s'])<1e-13 and
              max(abs(x-y) for x,y in zip(frame['camera_pose']['position_m'],trace[k]['camera_world_pos_m']))<1e-12,
              'RGB-D is not associated with the actual physical state')
    if not stopped:
        check(len(frame_rows)==result['complete_visual_capture_calls']==(physical_count*3//100)+1,
              'missing scheduled RGB-D source boundary')
    return dict(status='REPLAY_STOPPED_TRIAL_AUDITED' if stopped else 'RAW_PHYSICS_REFERENCE_RECONCILIATION_PASS',
        physical_steps=physical_count,trajectory_rows=len(trace),corr_reference_change_count=changed,
        before_transition_camera_change=camera_initial,motion_phase_camera_change=camera_motion,
        start_to_end_camera_change=pose_difference(trace[-1],trace[0]),checkpoint_snapshots=verified,
        support_rows=sum(t['active_support'] for t in trace),
        target_contact_rows=sum(t['actual_robot_target_contact'] for t in trace),
        support_force_range_n=range_of(t['support_force_up_n'] for t in trace),
        max_settled_target_center_change_m=max(t['position_displacement_m'] for t in trace),
        max_arm_error_rad=max(t['arm_tracking_error_rad'] for t in trace),
        max_finger_error_m=max(t['finger_tracking_error_m'] for t in trace),
        actual_vision_frame_count=len(frame_rows),
        guard_stop=result['termination_reason'] if stopped else None,
        source_group_id=current_group,simulation_only=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args()
    print(json.dumps(audit(args.root),indent=2,ensure_ascii=False,allow_nan=False))
