"""Verify the actual sole trial against the independent frozen motion sources."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct


def read(p):
    return json.loads(p.read_bytes())


def rows(p):
    with p.open(encoding='utf-8') as f:
        for line in f:
            yield json.loads(line)


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def pack(values):
    return struct.pack('<'+'d'*len(values),*values)


def audit(root,trial):
    cfg_path=root/'configs/contact_policy.json'
    cfg=read(cfg_path)
    protocol=read(root/'configs/protocol.json')
    w=read(trial/'observation_result.json')
    iso=read(trial/'isolation_result.json')
    assert sha(cfg_path)==protocol['policy_sha256']
    for key in ('model','source_snapshot','native_admission','closure_admission','reference_trajectory',
                'vision_config','native_isolation','contact_regions','tactile_protocol'):
        assert sha(root/cfg[key]['path'])==cfg[key]['sha256'],key
    source=read(root/cfg['source_snapshot']['path'])
    reference=read(root/cfg['reference_trajectory']['path'])
    closure=read(root/cfg['closure_admission']['path'])
    trial_start=read(trial/'start_snapshot.json')
    assert pack(trial_start['state'])==pack(source['state']) and trial_start['source_step']==source['source_step']
    assert iso['sandbox']['private_namespace_verified'] and not any(iso[k] for k in (
             'source_changed','import_violations','boundary_attempts'))
    if w['real_mj_step_calls']:
        first=read(trial/'formal_first_anchor_gate.json')
        write=read(trial/'first_actual_reference_write.json')
        frame=next(rows(trial/'vision/frames.jsonl'))
        assert first['status']=='PASS' and first['real_mj_step_calls']==first['ctrl_write_calls']==0
        assert first['frame_uid']==frame['frame_uid'] and frame['processing_completed_ns']<=write['monotonic_ns']
    hold_path=trial/'decisions/stop_summary.json'
    stop=read(hold_path) if hold_path.is_file() else {}
    hold_takeover=stop.get('takeover_source_step')
    original_step=source['source_step']
    hold=None
    counts=Counter()
    phases=Counter()
    guard_stops=[]
    duration=w['real_mj_step_calls']
    dt=cfg['budget']['dt_s']
    previous=None
    for index,row in enumerate(rows(trial/'trajectory.jsonl')):
        assert row['step']==index and row['source_step']==original_step+index
        assert abs(row['simulation_time_s']-(source['simulation_time_s']+dt*index))<=1e-7
        assert all(math.isfinite(x) for field in ('qpos','qvel','ctrl') for x in row[field])
        assert row['ctrl_writer_calls']==index
        if row['guard_failure']:
            guard_stops.append({'source_step':row['source_step'],'phase':row['phase'],'reason':row['guard_failure']})
        elif row['phase'] not in ('finite_closure','post_stop_observe'):
            assert not row['actual_robot_target_contact']
        phases[row['phase']]+=1
        counts['all_boundaries']+=1
        counts['active_support']+=int(row['active_support'])
        counts['strict_active_pad_contact_boundaries']+=int(any(x['pad_region_qualified'] and x.get('active_force_contact')
                                                for x in row['strict_pad_contacts']))
        counts['forbidden_pair_boundaries']+=int(bool(row['forbidden_non_support_pairs']))
        if index<=cfg['budget']['approach_steps']:
            expected_index=max(0,index-1)
            assert row['applied_reference_index']==expected_index
            sample=reference['samples'][expected_index]
            assert pack(row['ctrl'])==pack([*sample['arm_position_rad'],*reference['fixed_finger_ctrl_m']])
            counts['exact_approach_boundaries']+=1
        else:
            assert row['phase'] in ('finite_closure','post_stop_observe')
            assert row['applied_reference_index'] is None
            assert pack(row['ctrl'][:6])==pack(reference['samples'][-1]['arm_position_rad'])
            gap=row['ctrl'][-1]-row['ctrl'][-2]
            assert closure['minimum_commanded_opening_m']-1e-12<=gap<=.05+1e-12
            if previous:
                last_gap=previous['ctrl'][-1]-previous['ctrl'][-2]
                assert -1e-12<=last_gap-gap<=closure['closure_opening_speed_m_s']*dt+1e-12
            if hold_takeover is not None and row['source_step']>hold_takeover:
                hold=previous['ctrl'] if hold is None else hold
                assert pack(row['ctrl'])==pack(hold)
                counts['held_exact_reference_boundaries']+=1
            counts['closure_or_hold_boundaries']+=1
        previous=row
    assert counts['all_boundaries']==duration+1 and w['ctrl_write_calls']==duration
    assert abs(previous['simulation_time_s']-w['terminal_simulation_time_s'])<1e-12
    return dict(status='ACTUAL_CONTACT_WORKER_REFERENCE_READBACK_PASS',source_step=source['source_step'],
        simulation_derived=True,actual_physical_trials=int(duration>0),actual_mj_step_calls=duration,
        actual_ctrl_write_calls=w['ctrl_write_calls'],per_boundary_counts=dict(counts),phases=dict(phases),
        known_guard_stops=guard_stops,takeover_source_step=hold_takeover,
        first_last_source_steps=[original_step,previous['source_step']],new_mj_steps_or_predictions_in_readback=0,
        new_independent_initializations=0,trajectory_sha256=sha(trial/'trajectory.jsonl'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    a=p.parse_args()
    print(json.dumps(audit(a.root.resolve(),a.trial.resolve()),ensure_ascii=False,indent=2))
