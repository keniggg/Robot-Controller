"""Read back sealed causal rows, cumulative edges and output availability, without supervision."""
import argparse
from collections import Counter
from itertools import zip_longest
from pathlib import Path
import numpy as np

from prepare_causal_mask_prop import PREFIX, dump
from regression_inputs import digest, json_obj, jsonl


def require(check, context):
    if not check:
        raise ValueError(context)


def confirm_branch(root, group, expected):
    directory = root/'predictions/causal'/group
    rows = directory/'causal_rows.jsonl'
    profile = directory/'offline_processing_clock.jsonl'
    receipt = json_obj(directory/'causal_replay_receipt.json')
    require(receipt['status']=='PASS' and receipt['supervision_loaded'] is False
            and receipt['rows_sha256']==digest(rows)
            and receipt['offline_clock_sha256']==digest(profile),group)
    input_id=expected['path']
    require(expected==receipt['input_manifest'] and expected['sha256']==digest(root/input_id),group)
    refs = {'V1':None,'V2':None}
    matrices = {'V1':None,'V2':None}
    last_detector = None
    clock_end = None
    counts=Counter()
    rows_iter = iter(jsonl(rows))
    freeze = json_obj(root/input_id)
    for frame, timing in zip_longest(freeze['frames'],jsonl(profile)):
        require(frame is not None and timing is not None,group)
        key = frame['frame_id']
        uid = frame['frame_uid']
        start, finish = timing['processing_started_monotonic_ns'],timing['processing_finished_monotonic_ns']
        require(timing['frame_uid']==uid and timing['frame_id']==key and start<=finish
                and (clock_end is None or clock_end<=start)
                and finish-start==timing['processing_duration_ns'],uid)
        clock_end=finish
        if frame['anchor_newly_delivered']:
            last_detector=frame
        for method in refs:
            row = next(rows_iter)
            require(row['method']==method and row['frame_id']==key and row['frame_uid']==uid and
                    row['accepted_anchor']==frame['accepted_anchor'],uid)
            t = row['transform']
            clock = row['delivery_step']
            require(row['source_step']<=clock,uid)
            if last_detector is not None:
                require(t['detector_anchor_frame_id']==last_detector['frame_id'] and
                        t['detector_anchor_source_step']==last_detector['source_step'] and
                        t['detector_anchor_delivery_step']==last_detector['delivery_step'] and
                        t['detector_anchor_source_time_s']==last_detector['source_time_s'] and
                        t['detector_anchor_delivery_time_s']==last_detector['delivery_time_s'] and
                        last_detector['source_step']<=last_detector['delivery_step']<=clock,uid)
            require(t['transform_to_frame_id']==key and t['reference_frame_id']==refs[method] and
                    (t['H_reference_to_current'] is None or t['transform_from_frame_id']==refs[method]),uid)
            mask = row['candidate_mask']
            require(t['state_installed']==bool(mask) and row['tracker_valid']==(bool(mask) and not t['anchor_reset']),uid)
            if t['anchor_reset']:
                require(frame['anchor_newly_delivered'] and mask and
                        t['H_reference_to_current'] is None and
                        np.array_equal(t['C_anchor_to_current'],np.eye(3)),uid)
                require(mask['sha256']==frame['accepted_anchor']['sha256'],uid)
                counts['same_detector_anchor_raster']+=1
            elif t['transform_valid']:
                require(refs[method] is not None and t['H_reference_to_current'] is not None,uid)
                h=np.vstack((t['H_reference_to_current'],(0.,0.,1.))).astype(np.float64)
                require(np.array_equal(t['C_anchor_to_current'],h @ matrices[method]),uid)
                counts['exact_affine_compositions']+=1
            elif mask:
                raise ValueError(f"Unverified transform installed: {uid}")
            if t['transform_valid'] and not mask:
                counts['proposed_but_rejected_transforms']+=1
            if mask:
                require(t['post_depth_mask_pixels']==mask['area_px'] and
                        t['installed_reference_frame_id']==key,uid)
                require(row['evidence_source_step']<=row['evidence_delivery_step']<=clock,uid)
                refs[method]=key
                matrices[method]=np.asarray(t['C_anchor_to_current'],dtype=np.float64)
            else:
                refs[method]=matrices[method]=None
                require(t['installed_reference_frame_id'] is None,uid)
                counts['tracker_reference_absent_or_cleared']+=1
            for gate in ('q1','q2'):
                valid=row[f'{gate}_state']=='VALID'
                require(row[f'{gate}_visual']==(mask if valid else None) and
                        row[f'{gate}_is_new_observation']==(valid and row['is_new_observation']),uid)
                if not valid and mask:
                    counts[f'{gate}_withheld_but_tracker_kept_reference']+=1
            if mask and method=='V2' and t.get('pre_depth_warp_pixels') is not None:
                require(t['post_depth_mask_pixels']<=t['pre_depth_warp_pixels'],uid)
                if t['post_depth_mask_pixels']<t['pre_depth_warp_pixels']:
                    counts['v2_current_dense_depth_removed_pixels_rows']+=1
            for field in ('candidate_mask','reject_proposal'):
                asset=row[field]
                if asset is None:
                    continue
                file=(root/asset['path']).resolve(strict=True)
                require(directory in file.parents and digest(file)==asset['sha256'],uid)
                counts[f'hash_verified_{field}']+=1
            counts['rows']+=1
        counts['exposures']+=1
    require(next(rows_iter,None) is None and receipt['exposures']==counts['exposures']
            and receipt['method_rows']==counts['rows'],group)
    return dict(counts)


def feedback(root):
    base = root/'results/baseline/flow_trace.jsonl'
    receipt = json_obj(root/'results/baseline/causal_replay_receipt.json')
    require(digest(base)==receipt['outputs']['flow_trace']['sha256'],str(base))
    new = root/'predictions/causal/CONTACT__nominal/causal_rows.jsonl'
    candidate = {(r['frame_id'],r['method']):r for r in jsonl(new)}
    windows=Counter()
    selected=[]
    for old in jsonl(base):
        now = candidate[old['frame_id'], old['method']]
        flow = old.get('flow',{})
        t=now['transform']
        lhs=flow.get('affine_old_to_new')
        rhs=t['H_reference_to_current']
        old_ref=flow.get('reference_frame_id')
        same_ref=old_ref is not None and old_ref==t['transform_from_frame_id']
        corners=flow.get('corners')
        old_count=len(corners) if corners is not None else None
        new_count=now['diagnostics'].get('features_detected')
        comparable=lhs is not None and rhs is not None and same_ref
        if comparable:
            windows[f"{old['method']}_same_refs_both_have_H"]+=1
            d=float(np.max(np.abs(np.asarray(lhs)-np.asarray(rhs))))
            if d!=0:
                windows[f"{old['method']}_nonidentical_H_in_windows"]+=1
        else:
            d=None
        if same_ref and old_count is not None and new_count is not None and old_count!=new_count:
            windows[f"{old['method']}_corner_count_differs"]+=1
        if old['frame_id'] in (341,345,790,803,815,999,1000,1012):
            selected.append({'frame_id':old['frame_id'],'method':old['method'],
                'old_H':lhs,'new_H':rhs,'old_reference':old_ref,'new_reference':t['transform_from_frame_id'],
                'old_features_detected':old_count,'new_features_detected':new_count,
                'max_absolute_affine_coefficient_delta':d,
                'new_pre_depth_warp_pixels':t['pre_depth_warp_pixels'] if 'pre_depth_warp_pixels' in t else None,
                'new_post_depth_mask_pixels':t['post_depth_mask_pixels']})
    return {'counts_across_p0_selected_windows_only':dict(windows),'selected_rows':selected,
            'old_trace_rows':sum(1 for _ in jsonl(base)),
            'old_trace_sha256':digest(base),'causal_rows_sha256':digest(new)}


def main(root):
    freeze = json_obj(root/'configs/causal_mask_prop_freeze.json')['inputs']
    branch_audits = {key: confirm_branch(root,key,exp) for key,exp in freeze.items() if key!=PREFIX}
    dump(root/'results/causal_transform_contract_audit.json',{
        'status':'PASS','supervision_opened':False,'branches':branch_audits,
        'feedback_vs_original_partial_window_trace':feedback(root),
        'interpretation':'Nonidentical affine estimates with the same frame references are an observed consequence along the full causal pipeline; equal corner counts do not establish equal point distributions.',
        'new_physics_render_inference_or_hardware':0,
    })


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args()
    main(args.root.resolve(strict=True))
