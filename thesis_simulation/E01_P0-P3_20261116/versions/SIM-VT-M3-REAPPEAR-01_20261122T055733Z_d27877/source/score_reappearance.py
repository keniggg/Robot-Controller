"""Join the sealed current rollout with its own independent geometry and raster scoring."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

from score_contact_coobs import digest, read, require, rows, save, table
from analyze_m3_online import pinned

METHODS=('V1','V2')
OUT='FULLY_OUT_OF_FRAME'
IN='FULLY_IN_FRAME'
PART='PARTIALLY_OUT_OF_FRAME'
SCORES='results/coobs'

def csv_rows(path):
    with path.open(encoding='utf-8',newline='') as stream:
        return list(csv.DictReader(stream))

def num(text):
    return float(text) if text not in ('',None) else None

def bands(records,key='geometry_state',predicate=lambda row:row['geometry_state']==OUT,step=1):
    active=[]; result=[]
    for row in records:
        if active and (not predicate(row) or row['source_step']!=active[-1]['source_step']+step):
            result.append(active);active=[]
        if predicate(row):
            active.append(row)
    if active: result.append(active)
    return result

def bound_span(block):
    a,b=block[0],block[-1]
    return dict(first_source_step=a['source_step'],last_source_step=b['source_step'],
                first_s=a['time_s'],last_s=b['time_s'],span_s=round(b['time_s']-a['time_s'],12),records=len(block))

def mask_ref(record):
    return record['sha256'] if record else None

def score(root,trial):
    raw=trial/'vision'
    seal=read(root/'audit/online_prediction_seal.json')
    paths={k:pinned(root,v) for k,v in seal['records'].items()}
    require(paths['vision/frames.jsonl']==raw/'frames.jsonl','Wrong sealed trial')
    geometry=root/'supervision/visible_frames.jsonl'
    latest=read(geometry.parent/'visibility_summary.json')
    require(pinned(root,latest['index'])==geometry and latest['prediction_stream_sha256']==seal['records']['vision/tracking_q1.jsonl']['sha256'],
            'Offline visibility and online prediction seal mismatch')
    geom={r['frame_id']:r for r in rows(geometry)}
    pred={(r['frame_id'],r['method']):r for r in rows(paths['vision/tracking_q1.jsonl'])}
    result={r['frame_id']:r for r in rows(paths['vision/result_delivery.jsonl'])}
    eval_={(int(r['frame_id']),r['method']):r for r in csv_rows(root/SCORES/'exposure_evaluation.csv')}
    detects={r['frame_id']:r for r in rows(paths['vision/detections.jsonl'])}
    config=read(root/'plans/approach/reappearance_gate.json')
    side=read(root/'plans/approach/reference_trajectory.json')['stage_intervals']
    worker=read(trial/'observation_result.json')
    guardfile=trial/'reappearance_continuation.json'
    gate=read(guardfile) if guardfile.is_file() else {}
    records=[];anchor_history={}
    for f in rows(paths['vision/frames.jsonl']):
        fid=f['frame_id']; t=f['source_time_s']; step=f['source_step']; ix=step-worker['source_step']
        v=geom[fid]; used=result.get(fid); detector=detects.get(fid,{})
        require(v['frame_uid']==f['frame_uid'] and v['source_step']==step,'Supervision frame identity')
        check=v['box_skin_fov_geometry']
        geo=check['geometry_state'] if v['valid'] else 'UNKNOWN_SUPERVISOR'
        if geo==OUT and (v['projected_area_px'] or v['visible_area_px']):
            geo='UNKNOWN_PROJECTION_RASTER_DISAGREEMENT'
        section=next((k for k,x in side.items() if x['start_step']<=ix<x['end_exclusive_step']),f['phase'])
        if f['accepted_detector_anchor']:
            anchor_history[fid]=t
        anchor_id=max(anchor_history,default=None)
        row=dict(frame_id=fid,frame_uid=f['frame_uid'],source_step=step,local_step=ix,time_s=t,
            phase=f['phase'],planned_section=section,geometry_state=geo,
            envelope_full_px2=check['full_area_px2'] if v['valid'] else None,
            envelope_in_frame_px2=check['in_frame_area_px2'] if v['valid'] else None,
            fov_envelope_ratio=check['fov_ratio'] if v['valid'] else None,
            renderer_full_projection_px=v['full_projection_area_px'] if v['valid'] else None,
            renderer_fov_ratio=v['fov_coverage_ratio'] if v['valid'] else None,
            projected_in_frame_px=v['projected_area_px'] if v['valid'] else None,
            visible_gt_px=v['visible_area_px'] if v['valid'] else None,
            detector_scheduled=f['detection_scheduled'],detector_status=f['detection_status'],
            accepted_detector_anchor=f['accepted_detector_anchor'],last_anchor_id=anchor_id,
            last_anchor_age_s=t-anchor_history[anchor_id] if anchor_id is not None else None,
            publish_ns=f.get('publish_ns'),receive_ns=f.get('receive_ns'),consume_end_ns=f.get('consume_end_ns'),
            delivered_and_consumed=bool(used),
            raw_rgb=f['rgb_path'],raw_rgb_sha256=f['rgb_sha256'],raw_depth=f['depth_path'],raw_depth_sha256=f['depth_sha256'],
            projected_gt_path=v['projected_mask']['path'],visible_gt_path=v['visible_mask']['path'],
            projected_gt_sha256=v['projected_mask']['sha256'],visible_gt_sha256=v['visible_mask']['sha256'])
        reset_checks=[]
        for method in METHODS:
            m=pred.get((fid,method),{}); method_eval=eval_[fid,method]; pre=method.lower()+'_'
            available=bool((used or {}).get('methods',{}).get(method,{}).get('available'))
            require(available==bool(m.get('available_mask')),'Publication contradicted frozen quality mask availability')
            main=mask_ref(m.get('mask')); base=mask_ref(m.get('base_mask')); seed=m.get('m3_anchor') or {}
            reset=bool(f['accepted_detector_anchor'] and m.get('evidence_kind')=='detector'
                    and m.get('evidence_frame_id')==fid and m.get('last_detector_frame_id')==fid
                    and seed.get('frame_id')==fid and not m.get('m3_update') and m.get('m3_added_pixels')==0
                    and main==base==mask_ref(detector.get('mask')) and main is not None)
            reset_checks.append(reset)
            row.update({pre+k:v for k,v in dict(q1=m.get('q1_state'),q2=m.get('q2_state'),
                q1_reason=m.get('q1_reason'),q2_reason=m.get('q2_reason'),raw_failure=m.get('original_visual_failure_reason'),
                available=available,expanded_px=m.get('m3_added_pixels'),
                current_update=bool(m.get('m3_update') and m.get('evidence_frame_id')==fid and m.get('evidence_source_step')==step),
                evidence_kind=m.get('evidence_kind'),evidence_frame_id=m.get('evidence_frame_id'),
                tracker_anchor_id=m.get('last_detector_frame_id'),m3_anchor_id=seed.get('frame_id'),
                m0_mask=(m.get('base_mask') or {}).get('path'),m3_mask=(m.get('mask') or {}).get('path'),
                m0_sha256=base,m3_sha256=main,
                m0_iou=num(method_eval['m0_iou']),m3_iou=num(method_eval['m3_iou']),
                fp_px=num(method_eval['m3_fp_px']),fn_px=num(method_eval['m3_fn_px']),
                added_correct_px=num(method_eval['added_correct_px']),added_error_px=num(method_eval['added_error_px']),
                anchor_passthrough=reset).items()})
        row['anchor_passthrough_both']=all(reset_checks)
        records.append(row)
    studied=[r for r in records if side['exit_fov']['start_step']<=r['local_step']<=config['continue_approach_step']]
    outside=[r for r in records if r['geometry_state']==OUT]
    out_phases=[r for r in studied if r['geometry_state']==OUT]
    contiguous=[]
    block=[]
    for r in studied:
        if r['geometry_state']==OUT:
            block.append(r)
        elif block:
            contiguous.append(block);block=[]
    if block: contiguous.append(block)
    primary=max(contiguous,key=len,default=[])
    late=[r for r in records if primary and r['frame_id']>primary[-1]['frame_id']]
    entry=next((r for r in late if r['geometry_state'] in (PART,IN) and (r['projected_in_frame_px'] or 0)>0),None)
    returned=[r for r in late if entry and r['frame_id']>=entry['frame_id'] and r['local_step']<=config['continue_approach_step']]
    first_scheduled=next((r for r in returned if r['detector_scheduled']),None)
    first_full=next((r for r in returned if r['geometry_state']==IN),None)
    new_anchor=next((r for r in returned if r['accepted_detector_anchor']),None)
    gate_anchor=next((r for r in records if r['frame_id']==(gate.get('new_anchor') or {}).get('frame_id')),None)
    anchor=gate_anchor or new_anchor
    updates=[]
    for r in returned:
        if anchor and r['frame_id']>anchor['frame_id'] and all(r[m+'_current_update'] and r[m+'_available'] and
              (r[m+'_m3_anchor_id'] or -1)>=anchor['frame_id'] for m in ('v1','v2')):
            updates.append(r)
    qualified=[r for r in updates if all((r[m+'_m3_iou'] or 0)>=.50 for m in ('v1','v2'))]
    first_update=next((r for r in returned if new_anchor and r['frame_id']>new_anchor['frame_id']
                       and all(r[m+'_current_update'] and r[m+'_available']
                               and r[m+'_m3_anchor_id']==new_anchor['frame_id']
                               and (r[m+'_m3_iou'] or 0)>=.50 for m in ('v1','v2'))),None)
    wrong=[r for r in outside if r['v1_available'] or r['v2_available']]
    destination=root/'results/reappearance';destination.mkdir()
    def write(name,data):
        if data:
            table(destination/name,data)
        else:
            (destination/name).write_text('frame_id,frame_uid,geometry_state,reason\n',encoding='utf-8')
    write('stages_by_exposure.csv',records)
    write('fully_out_of_frame.csv',outside)
    write('return_anchor_and_recovery.csv',returned)
    write('current_m3_after_new_anchor.csv',updates)
    trace_path=root/'supervision'/f'visibility_{trial.name[-3:]}_00'/'actual_excursion_geometry_2ms.jsonl'
    trace=list(rows(trace_path)) if trace_path.is_file() else []
    measured=bands(trace)
    primary_measured=max(measured,key=len,default=[])
    def brief(r):
        if not r: return None
        return {k:r[k] for k in ('frame_uid','frame_id','source_step','time_s','planned_section','geometry_state',
          'detector_status','accepted_detector_anchor','last_anchor_age_s','v1_q1','v1_q2','v1_m3_iou','v2_m3_iou',
          'v1_expanded_px','v2_expanded_px','anchor_passthrough_both','consume_end_ns')}
    summary=dict(status='MEASURED',formal_exposures=len(records),
        geometry_counts=dict(Counter(r['geometry_state'] for r in records)),excursion_partial_exposures=sum(r['geometry_state']==PART for r in studied),
        full_out_exposures=len(outside),excursion_full_out_exposures=len(out_phases),largest_consecutive_full_out_exposures=len(primary),
        full_out_wrong_available_exposures=len(wrong),wrong_available_frame_ids=[r['frame_id'] for r in wrong],
        any_m3_updates_in_full_out=sum(r['v1_current_update'] or r['v2_current_update'] for r in outside),
        full_out_last_anchor_age_max_s=max((r['last_anchor_age_s'] for r in outside if r['last_anchor_age_s'] is not None),default=None),
        full_out_quality_states={m:{k:dict(Counter(r[m+'_'+k] for r in outside)) for k in ('q1','q2')} for m in ('v1','v2')},
        outside_exposure_span_s=round(primary[-1]['time_s']-primary[0]['time_s'],12) if primary else None,
        independent_largest_out_block_2ms=bound_span(primary_measured) if primary_measured else None,
        first_outside=brief(primary[0]) if primary else None,last_outside=brief(primary[-1]) if primary else None,
        first_reentry=brief(entry),first_fully_in_after_reentry=brief(first_full),first_scheduled_after_reentry=brief(first_scheduled),
        first_new_anchor_after_reentry=brief(new_anchor),guard_accepted_anchor=brief(gate_anchor),
        old_anchor_superseded_and_passthrough=bool(anchor and anchor['anchor_passthrough_both']),
        usable_current_post_anchor_updates=len(updates),qualified_current_post_anchor_updates=len(qualified),
        qualified_m3_first=brief(qualified[0]) if qualified else None,
        first_qualified_m3_after_first_new_anchor=brief(first_update),
        first_new_anchor_to_qualified_m3_sim_s=round(first_update['time_s']-new_anchor['time_s'],12) if first_update else None,
        first_new_anchor_to_qualified_m3_wall_ms=(first_update['consume_end_ns']-new_anchor['consume_end_ns'])/1e6 if first_update else None,
        anchor_to_qualified_m3_sim_s=round(qualified[0]['time_s']-anchor['time_s'],12) if qualified else None,
        anchor_to_qualified_m3_wall_ms=(qualified[0]['consume_end_ns']-anchor['consume_end_ns'])/1e6 if qualified else None,
        post_anchor_additional_tp_px={m:int(sum(r[m+'_added_correct_px'] or 0 for r in updates)) for m in ('v1','v2')},
        post_anchor_additional_fp_px={m:int(sum(r[m+'_added_error_px'] or 0 for r in updates)) for m in ('v1','v2')},
        gate_status=gate.get('status'),gate_reasons=gate.get('reasons',[]),
        independent_offline_only=True,hidden_geometry_provided_to_online_vision=False,
        projection_ratio_scope='convex projected enclosure of box and single-bone skin; full-out only when intersection area and native unoccluded raster areas are zero',
        trace_2ms={'path':trace_path.relative_to(root).as_posix(),'sha256':digest(trace_path)} if trace else None,
        post_anchor_quality_states={m:{k:dict(Counter(r[m+'_'+k] for r in returned)) for k in ('q1','q2')} for m in ('v1','v2')},
        files={p.name:digest(p) for p in sorted(destination.glob('*.csv'))})
    save(destination/'summary.json',summary)
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    root=a.root.resolve()
    print(json.dumps(score(root,root/'raw/contact_attempt_001'),ensure_ascii=False,indent=2))
