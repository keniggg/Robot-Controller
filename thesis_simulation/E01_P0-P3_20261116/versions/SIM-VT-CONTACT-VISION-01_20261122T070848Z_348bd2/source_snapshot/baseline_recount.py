"""Recount the sealed source's own baseline independently of both replay branches."""
import csv
import hashlib
import json
import statistics
from collections import Counter
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[1]
P = Path(json.loads((D/'configs/active_schedule.json').read_text())['parent'])
RUN = P/'raw/contact_attempt_001'
V = RUN/'vision'


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def checked_mask(root, entry):
    p = root / entry['path']
    assert hashlib.sha256(p.read_bytes()).hexdigest() == entry['sha256']
    return np.load(p, allow_pickle=False).astype(bool)


def main():
    frames = list(rows(V/'frames.jsonl'))
    detections = list(rows(V/'detections.jsonl'))
    next_step = list(rows(V/'next_integration.jsonl'))
    deliveries = list(rows(V/'result_delivery.jsonl'))
    tracks = {(r['frame_id'], r['method']):r for r in rows(V/'tracking_q1.jsonl')}
    truth = list(rows(P/'supervision/visible_frames.jsonl'))
    assert len(frames) == len(detections) == len(next_step) == len(deliveries) == len(truth) == 1424
    assert len(tracks) == 2848
    for i,(frame,det,nxt,delivery,reference) in enumerate(zip(frames,detections,next_step,deliveries,truth)):
        assert all(v['frame_id'] == i and v['frame_uid'] == frame['frame_uid'] for v in (frame,det,nxt,delivery,reference))
        assert frame['regular_sample'] and frame['formal_run_exposure']
        assert det['scheduled']==frame['detection_scheduled'] and frame['accepted_detector_anchor']==det['accepted_detector_anchor']
        assert delivery['source_step']==frame['source_step']<=delivery['delivery_step']
        assert frame['capture_started_ns']<=delivery['publish_ns']<=delivery['receive_ns']<=delivery['consume_ns']<=delivery['consume_end_ns']<=nxt['next_integration_start_ns']
    contact = [v['frame_id'] for v in truth if v['recorded_robot_target_contact']]
    assert contact == list(range(1411,1424))
    anchors = [r for r in detections if r['accepted_detector_anchor']]
    last = anchors[-1]
    after = [r for r in detections if r['frame_id'] > last['frame_id'] and r['scheduled']]
    tactile = list(rows(RUN/'tactile/abstract_deliveries.jsonl'))
    samples = list(rows(RUN/'tactile/abstract_samples.jsonl'))
    assert len({r['sample_id'] for r in tactile}) == len(tactile) == len(samples)
    for s,t in zip(samples,tactile):
        assert s['source_step']==t['source_step']<=t['delivery_step']
        assert all(s[x]==t[x] for x in ('left','right','valid_left','valid_right'))
        assert t['source_monotonic_ns']<=t['delivery_monotonic_ns']<=t['receive_monotonic_ns']
    nonzero = [t for t in tactile if (t['valid_left'] and t['left']>0) or (t['valid_right'] and t['right']>0)]
    assert len(nonzero)==87 and abs(nonzero[0]['delivery_time_s']-94.296)<1e-6
    candidate_decisions=0
    n_decisions=0
    for decision in rows(RUN/'decisions/coobservation_candidate.jsonl'):
        n_decisions+=1
        candidate_decisions+=bool(decision['online_candidate_methods'])
    table=[]
    # Evaluation-only final 32 distinct exposures, as requested. Compare against
    # the preceding terminal_hold boundary in the result for clarity.
    for frame in frames[-32:]:
        i=frame['frame_id']
        ref=truth[i]
        assert ref['valid'] and ref['rgb_matches_online'] and ref['depth_matches_online']
        true_mask=checked_mask(P,ref['visible_mask'])
        for method in ('V1','V2'):
            t=tracks[i,method]
            assert t['frame_uid']==frame['frame_uid']
            pred=checked_mask(V,t['m3_mask'])
            tp=int(np.count_nonzero(pred & true_mask))
            fp=int(np.count_nonzero(pred & ~true_mask))
            fn=int(np.count_nonzero(~pred & true_mask))
            table.append(dict(frame_id=i, source_step=frame['source_step'], time_s=frame['source_time_s'],
                      phase=frame['phase'],contact=ref['recorded_robot_target_contact'],method=method,
                      scheduled=detections[i]['scheduled'], detection_status=detections[i]['status'],
                      q1=t['q1_state'],q2=t['q2_state'],available=t['available_for_use'],
                      m3_sha256=t['m3_mask']['sha256'],reference_sha256=ref['visible_mask']['sha256'],
                      TP=tp,FP=fp,FN=fn,IoU=tp/(tp+fp+fn)))
    def counts(items,key): return dict(Counter(x[key] for x in items))
    methods={}
    for m in ('V1','V2'):
        group=[r for r in table if r['contact'] and r['method']==m]
        q1,q2=counts(group,'q1'),counts(group,'q2')
        med=statistics.median(r['IoU'] for r in group)
        assert q1=={'VALID':13} and q2=={'UNKNOWN':13} and round(med,4)==0.4823
        methods[m]=dict(q1=q1,q2=q2,m3_IoU_median=med,available=sum(r['available'] for r in group))
    assert last['frame_id']==975 and abs(last['source_time_s']-65.256)<1e-6
    precontact_misses=sum(r['frame_id']<contact[0] for r in after)
    assert counts(detections,'scheduled')[True]==475 and precontact_misses==145
    assert counts(after,'status')=={'no_detection':149} and len(after)-precontact_misses==4
    assert candidate_decisions==0
    out = D/'audit'
    with (out/'baseline_critical_32.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(table[0]));writer.writeheader();writer.writerows(table)
    data=dict(status='PASS',source_group_count=1,distinct_exposures=len(frames),
              scheduled=sum(t['scheduled'] for t in detections),detection_status=counts(detections,'status'),
              anchors=len(anchors),last_anchor_frame=last['frame_id'],last_anchor_s=last['source_time_s'],
              post_anchor_scheduled_misses=len(after),post_anchor_precontact_scheduled_misses=precontact_misses,final32=[frames[-32]['frame_id'],frames[-1]['frame_id']],
              final32_definition='evaluation only; last 32 distinct exposures, 19 pre-contact and 13 contact',
              terminal_hold_to_end_exposure_count=sum(f['frame_id']>=1391 for f in frames),
              contact_frames=contact,contact_checks=methods,
              scheduled_on_contact=sum(detections[i]['scheduled'] for i in contact),
              raw_tactile_samples=len(samples),tactile_deliveries=len(tactile),valid_nonzero=len(nonzero),
              first_nonzero_delivery_s=nonzero[0]['delivery_time_s'],historical_decisions=n_decisions,
              online_candidate_decisions=candidate_decisions,
              checked_visual_clock_chains=len(frames),checked_tactile_clock_chains=len(tactile),
              protocol_sha256=hashlib.sha256((D/'configs/active_schedule.json').read_bytes()).hexdigest())
    (out/'baseline_gate.json').write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    print(json.dumps(data))

if __name__=='__main__':
    main()
