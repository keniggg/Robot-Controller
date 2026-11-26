"""Recount actual detector and consumer clocks, physical-source anchors and causal tactile delivery."""
import bisect, csv, json
from collections import Counter
from pathlib import Path
import numpy as np
from input_custody import D,P,C,R,V,rows,save,csvout,sha

def ms(a,b):return (a-b)/1e6
def quant(arr):
    v=np.array(arr)
    return dict(n=len(v),total_ms=float(v.sum()),median_ms=float(np.median(v)),p95_ms=float(np.percentile(v,95)),p99_ms=float(np.percentile(v,99)),max_ms=float(v.max()))
def main():
    frames=list(rows(V/'frames.jsonl'));det=list(rows(V/'detections.jsonl'));deliver=list(rows(V/'result_delivery.jsonl'))
    mr={(r['frame_id'],r['method']):r for r in rows(V/'tracking_q1.jsonl')}
    tactile=list(rows(R/'tactile/abstract_deliveries.jsonl'))
    touch_ns=[t['receive_monotonic_ns'] for t in tactile]
    assert touch_ns==sorted(touch_ns)
    warm=json.loads((R/'vision_preflight/warmup/receipt.json').read_text())
    pre=next(rows(R/'vision_preflight/frames.jsonl'))
    extra=json.loads((C/'raw_replay/B/extra_detection.json').read_text())
    extra_ms=ms(extra['result']['inference_complete_ns'],extra['result']['inference_started_ns'])
    ages=[];cost=[];anchor=None
    for i,(f,r,pub) in enumerate(zip(frames,det,deliver)):
        assert f['frame_uid']==r['frame_uid']==pub['frame_uid']
        if r['accepted_detector_anchor']:anchor=f
        a=mr[i,'V1']; b=mr[i,'V2']
        usable={m:v['available'] for m,v in pub['methods'].items()}
        assert f['capture_start_ns']<=f['capture_end_ns']<=pub['publish_ns']<=pub['receive_ns']<=pub['consume_ns']<=pub['consume_end_ns']
        ix=bisect.bisect_right(touch_ns,f['capture_start_ns'])-1
        t=tactile[ix] if ix>=0 else None
        assert not t or t['source_step']<=t['delivery_step']<=f['source_step']
        age=(f['source_step']-anchor['source_step'])*0.002 if anchor else None
        ages.append(dict(frame_id=i,source_step=f['source_step'],sim_s=f['source_time_s'],phase=f['phase'],original_schedule=r['scheduled'],
            original_status=r['status'],original_anchor=r['accepted_detector_anchor'],anchor_frame=anchor['frame_id'] if anchor else None,anchor_age_s=age,
            previous_experiment_extra_call=i==extra['frame_id'],q1_V1=a['q1_state'],q2_V1=a['q2_state'],q1_V2=b['q1_state'],q2_V2=b['q2_state'],
            target_vote_V1=a['q2_features'].get('supported_target_fraction'),target_vote_V2=b['q2_features'].get('supported_target_fraction'),
            q2_reason_V1=a['q2_reason'],q2_reason_V2=b['q2_reason'],current_public_V1=usable['V1'],current_public_V2=usable['V2'],
            packet_delivered=True,capture_ns=f['capture_start_ns'],published_ns=pub['publish_ns'],received_ns=pub['receive_ns'],consume_end_ns=pub['consume_end_ns'],
            tactile_asof_capture_id=t['sample_id'] if t else None,tactile_nonzero_asof_capture=t['response_class']=='valid_nonzero' if t else None))
        infer=ms(r['inference_complete_ns'],r['inference_started_ns']) if r['scheduled'] else None
        cost.append(dict(origin='REAPPEAR_formal_warmed',frame_id=i,scheduled=r['scheduled'],call_ms=infer,capture_to_consume_ms=ms(pub['consume_end_ns'],f['capture_start_ns']),
          capture_ms=ms(f['capture_end_ns'],f['capture_start_ns']),detector_state=r['status'],substage_timers='unavailable_in_parent'))
    assert len(ages)==1424
    def row(group,frame,call,state,wall=None):
        return dict(origin=group,frame_id=frame,scheduled=True,call_ms=call,capture_to_consume_ms=wall,capture_ms=None,detector_state=state,substage_timers='unavailable_in_parent')
    warm_ms=ms(warm['inference_complete_ns'],warm['inference_started_ns'])
    pre_ms=ms(pre['detector_end_ns'],pre['detector_start_ns'])
    original=list(cost)
    cost.extend([row('REAPPEAR_explicit_warmup',-2,warm_ms,warm['detection_status']),row('REAPPEAR_preflight',-1,pre_ms,pre['detection_status'],ms(pre['consume_end_ns'],pre['capture_start_ns'])),
        row('CONTACT_VISION_B_first_predict',extra['frame_id'],extra_ms,extra['result']['status'])])
    const=[c for c in original if c['scheduled']]
    last=max(r['frame_id'] for r in ages if r['original_anchor'])
    first_stable={}
    for k in ('V1','V2'):
        end=len(ages)-1
        while end>0 and ages[end-1]['q2_'+k]=='UNKNOWN':end-=1
        first_stable[k]=end
    inputs=[V/'detections.jsonl',V/'result_delivery.jsonl',V/'tracking_q1.jsonl',V/'frames.jsonl',R/'tactile/abstract_deliveries.jsonl',
       R/'vision_preflight/warmup/receipt.json',R/'vision_preflight/frames.jsonl',V/'sequence_reset.json',C/'raw_replay/B/extra_detection.json',C/'raw_replay/B/receipt.json',C/'source_snapshot/replay_branch.py']
    for parent in (P,C):
        hashes={n:h for h,n in (x.split('  ',1) for x in (parent/'SHA256SUMS').read_text().splitlines())}
        for file in inputs:
            if parent in file.parents: assert hashes[str(file.relative_to(parent))]==sha(file)
    summary=dict(original_yolo=quant([c['call_ms'] for c in const]),original_capture_to_consume=quant([c['capture_to_consume_ms'] for c in original]),
      capture_to_consume_on_detect=quant([c['capture_to_consume_ms'] for c in const]), historical_explicit_warmup_ms=warm_ms, same_process_preflight_ms=pre_ms,
      reused_detector=json.loads((V/'sequence_reset.json').read_text())['resources_reused'], B_first_predict_f1391_ms=extra_ms,
      B_constructor_s=json.loads((C/'raw_replay/B/receipt.json').read_text())['weight_provenance']['model_load_wall_s'],
      anchors=sum(r['original_anchor'] for r in ages),last_anchor=last,last_anchor_sim_s=ages[last]['sim_s'],
      post_anchor_misses=sum(r['original_status']=='no_detection' for r in ages[last+1:]),
      first_persistent_q2_unknown=first_stable, last_usable={k:max(r['frame_id'] for r in ages if r['current_public_'+k]) for k in ('V1','V2')},
      tactile_nonzero=sum(t['response_class']=='valid_nonzero' for t in tactile),source_hashes={str(f):sha(f) for f in inputs})
    csvout(D/'anchor_age_timeline.csv',ages);csvout(D/'latency_audit.csv',cost);save(D/'results/timing_and_history.json',summary)
    source=dict(frames=[{k:r[k] for k in ('frame_id','sim_s','original_schedule','original_anchor','anchor_age_s','q2_V1','q2_V2','previous_experiment_extra_call')} for r in ages],
       nonzero=[{'delivery_s':t['delivery_time_s'],'left':t['left'],'right':t['right'],'sample_id':t['sample_id']} for t in tactile if t['response_class']=='valid_nonzero'])
    save(D/'figures/numerical_sources/F05.json',source)
    print({k:v for k,v in summary.items() if k not in ('source_hashes',)})
if __name__=='__main__':main()
