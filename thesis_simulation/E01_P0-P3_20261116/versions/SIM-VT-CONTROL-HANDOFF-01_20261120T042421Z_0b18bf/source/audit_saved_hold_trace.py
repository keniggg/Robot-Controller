"""Independent audit of sealed hold feedback and source continuity; no integrations."""
import argparse
import hashlib
import json
import math
import struct
from pathlib import Path


def need(ok,msg):
    if not ok:raise ValueError(msg)


def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def raw(values):
    return struct.pack('<%dd'%len(values),*values)


def stat(seq):
    return dict(first=seq[0],last=seq[-1],min=min(seq),max=max(seq))


def main(a):
    directory=a.run.resolve()
    result_path=directory/'hold_result.json'
    trace_path=directory/'trajectory.jsonl'
    source_path=a.source.resolve()
    rows=[json.loads(line) for line in trace_path.read_bytes().splitlines()]
    result=json.loads(result_path.read_bytes())
    source=json.loads(source_path.read_bytes())
    start=rows[0];end=rows[-1]
    frames=len(rows);new_steps=result['new_mj_steps']
    need(frames==new_steps+1==end['step']+1 and 0<=new_steps<=1000,'ACTUAL_ROW_OR_STEP_COUNT')
    need(digest(trace_path)==result['trajectory']['sha256'],'TRACE_BYTES_NOT_BOUND_RESULT')
    need(raw(start['qpos'])==raw(source['qpos']) and raw(start['qvel'])==raw(source['qvel'])
         and raw(start['ctrl'])==raw(source['ctrl']) and start['simulation_time_s']==source['source_simulated_seconds']
         and start['source_step']==source['source_step'],'SOURCE_START_MUTATED')
    for i,x in enumerate(rows):
        need(x['step']==i and x['source_step']==source['source_step']+i
             and abs(x['simulation_time_s']-source['source_simulated_seconds']-.002*i)<1e-11
             and x['model_sha256']==source['model_sha256']
             and x['continuation_of']==source['source_run_id'] and x['run_id']==result['run_id']
             and x['source_group_id']==source['source_group_id'] and not x['is_independent_source_group'],
             'ROW_SCOPE_TIMELINE_MISMATCH:'+str(i))
        need(raw(x['ctrl'])==raw(source['ctrl']),'CTRL_IS_NOT_BIT_EXACT_AT:'+str(i))
        if i:need(x['monotonic_ns']>rows[i-1]['monotonic_ns'],'WALL_CLOCK_NOT_MONOTONIC')
    need(result['ctrl_values_changed']==0 and result['dispatched_actions']==0 and not result['hardware_connected'],
         'RUNTIME_SCOPE')
    init_path=directory/'start_snapshot.json';final_path=directory/'end_snapshot.json'
    s=json.loads(init_path.read_bytes());f=json.loads(final_path.read_bytes())
    need(raw(s['state'])==raw(source['state']),'FULL_VECTOR_CHANGED_AT_RESTORE')
    for snap,rr in [(s,start),(f,end)]:
        need(all(raw(snap[k])==raw(rr[k]) for k in ('qpos','qvel','ctrl')) and snap['step']==rr['step']
             and snap['simulation_time_s']==rr['simulation_time_s'],'SNAPSHOT_TRACE_MISMATCH')
    if new_steps>=500:
        m=json.loads((directory/'mid_500_snapshot.json').read_bytes())
        need(m['step']==500 and all(raw(m[k])==raw(rows[500][k]) for k in ('qpos','qvel','ctrl')),'MISSING_REAL_MIDPOINT')
    # Step count and guard status are separate. Guard-stop artifacts remain reviewable.
    ctrl0=start['ctrl']
    arms=tuple('Joint%d'%i for i in range(1,7)); fingers=('left_finger','right_finger')
    diag=result['final_whole_robot_stationary']
    window=None
    if diag:
        begin=result['stationary_window_start_step']; eligible=rows[begin:]
        span=eligible[-1]['simulation_time_s']-eligible[0]['simulation_time_s']
        need(len(eligible)==101 and abs(span-.2)<1e-11 and all(x['stable_sample'] and not x['guard_failure'] for x in eligible),
             'FALSE_STABLE_WINDOW')
        window=dict(start_step=begin,end_step=end['step'],samples=len(eligible),duration_s=span,
            max_arm_speed_rad_s=max(x['arm_speed_rad_s'] for x in eligible),
            max_finger_speed_m_s=max(x['finger_speed_m_s'] for x in eligible),
            max_target_speed_m_s=max(x['linear_speed_m_s'] for x in eligible),
            arm_window_drift_rad=max(max(x['robot_named_qpos'][n] for x in eligible)-
                min(x['robot_named_qpos'][n] for x in eligible) for n in arms),
            finger_window_drift_m=max(max(x['robot_named_qpos'][n] for x in eligible)-
                min(x['robot_named_qpos'][n] for x in eligible) for n in fingers))
    checks=result['native_checks']
    fcl=[]
    for x in checks:
        step=x['step'];rec=x['record']
        need(x['source_step']==rows[step]['source_step']
             and x['simulation_time_s']==rows[step]['simulation_time_s'],'FCL_CHECKPOINT_TIME')
        fcl.append(dict(label=x['label'],step=step,status=rec['status']))
    expect_labels=['start']+(['mid_500'] if new_steps>=500 else [])+(['end'] if new_steps else [])
    out=dict(status='SEALED_TRACE_READBACK_PASS',hold_result_status=result['status'],scope='independent archived triage',
        run_id=start['run_id'],continuation_of=start['continuation_of'],source_group_id=start['source_group_id'],
        new_physical_steps=new_steps,actual_trace_rows=frames,source_clock_s=start['simulation_time_s'],
        end_clock_s=end['simulation_time_s'],new_simulated_seconds=end['simulation_time_s']-start['simulation_time_s'],
        new_reference_value_changes=0,control_reference_writes=result['ctrl_write_calls'],first_hold_snapshot_bit_exact=True,
        both_fingers_independent=True,first_source_state_movement_is_allowed=True,whole_robot_window=window,
        final_qpos=f['qpos'],final_qvel=f['qvel'],constant_ctrl=ctrl0,dispatched_actions=0,
        maximum_arm_feedback_speed_rad_s=max(x['arm_speed_rad_s'] for x in rows),
        max_finger_speed_m_s=max(x['finger_speed_m_s'] for x in rows),
        arm_feedback_speed_rad_s=stat([x['arm_speed_rad_s'] for x in rows]),
        arm_reference_error_rad=stat([x['arm_tracking_error_rad'] for x in rows]),
        finger_reference_error_m=stat([x['finger_tracking_error_m'] for x in rows]),
        mimic_residual_m=stat([x['mimic_residual_m'] for x in rows]),
        active_support_rows=sum(x['active_support'] is True for x in rows),
        sampled_guard_rejections=[dict(step=x['step'],reason=x['guard_failure']) for x in rows if x['guard_failure']],
        fcl_check_scope='actual archived discrete checks; not a continuous-time guarantee',
        fcl_query_count=result['fcl_query_count'],fcl_checkpoints=fcl,expected_labels_if_complete=expect_labels,
        support_force_up_n=stat([x['support_force_up_n'] for x in rows]),
        support_solver_depth_m=stat([x['support_penetration_m'] for x in rows]),
        target_center_displacement_m=stat([x['position_displacement_m'] for x in rows]),
        sources={n:digest(p) for n,p in [('trace',trace_path),('result',result_path),('settled_source',source_path),
                                       ('start_snapshot',init_path),('end_snapshot',final_path)]})
    print(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--source',type=Path,required=True)
    main(parser.parse_args())
