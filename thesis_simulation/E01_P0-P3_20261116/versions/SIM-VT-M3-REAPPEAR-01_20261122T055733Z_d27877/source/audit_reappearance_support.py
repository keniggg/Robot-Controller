"""Independently read actual pixel-support layers and the first tactile contact window."""
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from analyze_m3_online import pinned,binary
from score_contact_coobs import require,rows,read,save,digest

ROOT=Path(__file__).resolve().parents[1]

def main(root):
    trial=root/'raw/contact_attempt_001'
    vision=trial/'vision'
    study=root/'results/reappearance'
    def table(p):
        with p.open(encoding='utf-8-sig',newline='') as f:
            return list(csv.DictReader(f))
    summary=read(study/'summary.json')
    stage=table(study/'stages_by_exposure.csv')
    forward=table(study/'current_m3_after_new_anchor.csv')
    cover=table(study/'fully_out_of_frame.csv')
    first=summary.get('first_qualified_m3_after_first_new_anchor')
    panel=table(root/'results/coobs/contact_exposure_evaluation.csv')
    events=read(root/'results/coobs/events_timeline.json')
    physical=read(root/'results/physical_tactile_readback.json')
    sealed=read(root/'audit/online_trial_prediction_seal.json')
    stream=vision/'tracking_q1.jsonl'
    require(digest(stream)==sealed['identity'][stream.relative_to(root).as_posix()]['sha256'],'Sealed track rows changed')
    lookup={(r['frame_id'],r['method']):r for r in rows(stream)}
    work={int(x['frame_id']):'fully_out' for x in cover}
    work.update({int(x['frame_id']):'post_guard_anchor' for x in forward})
    if first and first['frame_id'] not in work: work[first['frame_id']]='post_first_anchor'
    pixels=Counter(); files=Counter()
    for fid,kind in sorted(work.items()):
        for method in ('V1','V2'):
            x=lookup[fid,method]
            asset=pinned(vision,x['m3_support'])
            require(digest(asset)==sealed['identity'][asset.relative_to(root).as_posix()]['sha256'],'Sealed support asset changed')
            files[kind]+=1
            with np.load(asset,allow_pickle=False) as z:
                layers={name:z[name].astype(bool) for name in ('appearance','geometry','joint','unknown','search')}
            joint=layers['joint']
            require(np.array_equal(joint,layers['appearance'] & layers['geometry']),'Recovery cue intersection differs')
            require(int(joint.sum())==x['m3_added_pixels'],'M3 addition ledger mismatch')
            base=binary(vision,x['base_mask'])
            final=binary(vision,x['mask'])
            if base is not None:
                require(final is not None and np.array_equal(final,base|joint),'Current M3 raster differs from recovery support')
            else:
                require(final is None and not joint.any(),'No-base frame expanded')
            pixels[kind]+=int(joint.sum())
    geo_last=(summary.get('last_outside') or {}).get('frame_id')
    geometry_return=next((x for x in stage if geo_last is not None and int(x['frame_id'])>geo_last
        and x['geometry_state'] in ('PARTIALLY_OUT_OF_FRAME','FULLY_IN_FRAME')),None)
    contact_v1=[x for x in panel if x['method']=='V1']
    prior_good=next((x for x in reversed(stage) if physical.get('actual_first_pad_contact') and
        float(x['time_s'])<=physical['actual_first_pad_contact']['time_s'] and x['v1_available']=='True' and x['v2_available']=='True'),None)
    tactile=events.get('first_nonzero_tactile_delivery') or None
    if tactile and prior_good:
        last_age=round(tactile['delivery_time_s']-float(prior_good['time_s']),12)
    else: last_age=None
    save(root/'audit/reappearance_support_contact_readback.json',dict(status='PASS',
         support_assets_by_scope=dict(files),joint_added_pixels_by_scope=dict(pixels),counts_sum_across_both_methods=True,
         sealed_tracking_sha256=digest(stream),entire_out_by_geometry_first_intersection=geometry_return,
         first_positive_independent_target_raster=summary.get('first_reentry'),
         contact_exposures_per_method=len(contact_v1),
         detector_schedule_and_result=dict(Counter(x['detector_status'] for x in contact_v1)),
         contact_m3_q1_v1=dict(Counter(x['m3_q1_state'] for x in contact_v1)),
         contact_m3_q2_v1=dict(Counter(x['m3_q2_state'] for x in contact_v1)),
         contact_q2_reason_v1=dict(Counter(x['m3_q2_reason'] for x in contact_v1)),
         contact_any_available=sum(bool(x['m3_available_mask_sha256']) for x in panel),
         last_available_both_before_contact=prior_good,last_available_age_s_at_first_nonzero_tactile=last_age))

if __name__=='__main__':
    main(ROOT)
