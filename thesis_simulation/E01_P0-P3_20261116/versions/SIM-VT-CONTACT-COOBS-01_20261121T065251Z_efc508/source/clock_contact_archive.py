"""Separate measured monotonic delivery latency from physical-clock freshness."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median


def rows(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def obj(path):
    return json.loads(path.read_bytes())


def values(samples):
    xs=sorted(samples)
    return dict(n=len(xs),median=median(xs),p95=xs[math.ceil(.95*len(xs))-1],min=xs[0],max=xs[-1]) if xs else dict(
        n=0,median=None,p95=None,min=None,max=None)


def run(root, trial):
    vision=rows(trial/'vision/frames.jsonl')
    completed=[x for x in vision if x['consumer_completed']]
    events={e['event']:e for e in rows(trial/'decisions/stop_receipts.jsonl')}
    tactile=obj(trial/'tactile/tactile_summary.json')
    contact=obj(trial/'first_active_pad_contact.json')
    anchor=obj(trial/'formal_first_anchor_gate.json')
    record=obj(trial/'observation_result.json')
    preflight=obj(trial/'same_process_preflight.json')
    assert preflight['actual_mj_step_calls']==preflight['actual_ctrl_write_calls']==0
    assert anchor['frame_uid']==completed[0]['frame_uid']
    assert all(x['processing_completed_ns']>=x['received_ns']>=x['published_ns']>=x['capture_started_ns']
               and x['source_time_s']<=x['delivery_time_s'] for x in completed)
    def lat(group):
        return values((x['processing_completed_ns']-x['capture_started_ns'])/1e6 for x in group)
    last_detect=next((x for x in reversed(completed) if x['accepted_detector_anchor']),None)
    delay=tactile['first_valid_nonzero_delivery']
    stop=events.get('stop_request_origin')
    takeover=events.get('hold_reference_written')
    confirmed=events.get('physical_stop_confirmed')
    now={
        'clock_scope':'simulation time and same-process monotonic wall recorded separately',
        'formal_rgbd':len(vision),'formal_complete':len(completed),'detector_outcomes':dict(Counter(x['detection_status'] for x in vision)),
        'capture_to_consume_end_scheduled_yolo_wall_ms':lat([x for x in completed if x['detection_scheduled']]),
        'capture_to_consume_end_tracking_only_wall_ms':lat([x for x in completed if not x['detection_scheduled']]),
        'formal_sim_observation_age_at_consume_s':values(x['observation_age_at_use_sim_s'] for x in completed),
        'last_valid_yolo_anchor_frame_uid':last_detect['frame_uid'] if last_detect else None,
        'last_valid_yolo_anchor_at_sim_s':last_detect['source_time_s'] if last_detect else None,
        'last_valid_yolo_anchor_age_at_first_contact_sim_s':contact['simulation_time_s']-last_detect['source_time_s']
            if last_detect else None,
        'first_contact_classification_to_first_nonzero_received_wall_ms':
            (delay['receive_monotonic_ns']-contact['monotonic_ns'])/1e6 if delay else None,
        'first_contact_to_first_nonzero_received_sim_s':
            delay['delivery_time_s']-contact['simulation_time_s'] if delay else None,
        'stop_request_to_takeover_wall_ms':(takeover['wall_ns']-stop['wall_ns'])/1e6 if stop and takeover else None,
        'stop_request_to_physical_confirmation_wall_ms':(confirmed['wall_ns']-stop['wall_ns'])/1e6 if stop and confirmed else None,
        'prep_and_warmup':record['wall_timing'],
        'prior_monotonic_scope':'last anchor clock comes from this same actual physical run',
        'trial_relative_path':trial.relative_to(root).as_posix(),
        'physical_steps_added_in_clock_readback':0,
    }
    return now


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    a=p.parse_args()
    print(json.dumps(run(a.root.resolve(),a.trial.resolve()),ensure_ascii=False,indent=2))
