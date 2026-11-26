"""Independently read back sealed chronology and sample Boolean recovery arrays."""
import argparse
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from prepare_causal_mask_prop import dump
from region_recovery import recover
from region_support_q2 import RegionSupportQ2
from regression_inputs import digest, json_obj
from replay_causal_mask_prop import array, sealed_bytes
from replay_contact_baseline import canonical, reader, require
from replay_region_recovery import (ADD_ARM,FIELDS,FULL,METHODS,OBSERVATIONS,OUT,PLAN,PREFIX,mask_sha)


def statistics(root, group, protocol, candidate_protocol_sha, q2_config):
    here = root/OUT/group
    receipt = json_obj(here/'receipt.json')
    rows = here/'rows.jsonl'
    require(receipt['status']=='PASS' and digest(rows)==receipt['rows_sha256']
            and receipt['supervision_loaded'] is False and receipt['candidate_protocol_sha256']==candidate_protocol_sha,
            'REPLAY_RUNTIME_AUDIT_SOURCE_CHANGED')
    require(receipt['new_mj_steps']==receipt['new_yolo_calls']==receipt['new_renders']==
            receipt['new_planning_calls']==receipt['new_training_calls']==receipt['hardware_connections']==0,
            'REPLAY_RUNTIME_ACTIVITY_CHANGED')
    roster = protocol['inputs'][group]['input']
    require(digest(root/roster['path'])==roster['sha256'],'REPLAY_RUNTIME_AUDIT_ROSTER_CHANGED')
    frames=json_obj(root/roster['path'])['frames']
    counter = Counter()
    sample_idx = {0,1,len(frames)//2,len(frames)-1}
    if group==FULL:
        sample_idx.update({963,964,1000,1006})
    expected_anchor = None
    raw_rows=reader(rows)
    samples = []
    previous_step = None
    for i,f in enumerate(frames):
        require(f['source_step'] <= f['delivery_step'] and f['source_time_s'] <= f['delivery_time_s'] and
                (previous_step is None or previous_step < f['source_step']),'BAD_ARCHIVED_FRAME_TIMING')
        previous_step=f['source_step']
        if f['anchor_newly_delivered']:
            expected_anchor=f
        for tracking_method in METHODS:
            row=next(raw_rows)
            require(row['method']==tracking_method and all(row[k]==f[k] for k in OBSERVATIONS),'BAD_RECOVERY_ROW_REFERENCE')
            require(f['frame_id']==row['frame_id'] and f['frame_uid']==row['frame_uid'],'BAD_RECOVERY_ROW_IDENTITY')
            trace=row['anchor_reference']
            if expected_anchor is not None:
                require(trace['asset']==expected_anchor['accepted_anchor'] and trace['frame_id']==expected_anchor['frame_id']
                    and trace['source_step']<=trace['delivery_step']<=row['delivery_step'],'BAD_ANCHOR_CAUSALITY')
            else:
                require(trace is None,'UNAUTHORIZED_APPEARANCE_ANCHOR')
            if not row['recovery_eligible']:
                require(row['appearance_count']==row['geometry_count']==row['joint_count']==row['search_count']==0,
                        'STALE_OR_ANCHOR_RECOVERY_OCCURRED')
            counts=row['base_count'],row['appearance_count'],row['geometry_count'],row['joint_count']
            for key,value in zip(('base_pixels','appearance_pixels','geometry_pixels','joint_pixels'),counts):
                counter[key]+=value
            for k,add in (('M0',0),('M1',counts[1]),('M2',counts[2]),('M3',counts[3])):
                a=row['arms'][k]
                require(a['predicted_area_px']==counts[0]+add and a['candidate_present']==bool(a['predicted_area_px']),
                        'UNEXPECTED_ARM_AREA')
                for gate in ('q1','q2'):
                    valid=a[gate+'_state']=='VALID' and a['candidate_present']
                    require(valid==a[gate+'_available'] and
                            a[gate+'_is_new_observation']==bool(valid and row['tracker']['is_new_observation']),
                            'ARM_AVAILABLE_STATE_MISMATCH')
                counter[tracking_method+'_'+k+'_q1_'+a['q1_state']]+=1
                counter[tracking_method+'_'+k+'_q2_'+a['q2_state']]+=1
            require(row['arms']['M4']['candidate_present'] is False and row['arms']['M4']['candidate_mask_sha256'] is None,
                    'REFERENCE_M4_HAS_CANDIDATE')
            if i not in sample_idx:
                continue
            settings=protocol['parameters']
            ref=RegionSupportQ2(q2_config)
            versions=root.parent
            load_color=lambda q: cv2.imdecode(np.frombuffer(sealed_bytes(versions,q),np.uint8),cv2.IMREAD_COLOR)
            if expected_anchor is not None:
                seed=array(np,sealed_bytes(versions,expected_anchor['accepted_anchor']),np.bool_)
                ref.anchor(load_color(expected_anchor['rgb']),seed)
            base=array(np,sealed_bytes(versions,row['baseline_ref']),np.bool_) if row['baseline_ref'] else None
            rgb=load_color(f['rgb'])
            depth=array(np,sealed_bytes(versions,f['depth']),np.float32)
            support=array(np,sealed_bytes(versions,f['support']),np.bool_)
            recovered,diag=recover(base,rgb,depth,support,f,ref,settings,row['recovery_eligible'])
            refp=row['asset']
            path=root/refp['path']
            require(digest(path)==refp['sha256'],'SAMPLED_RECOVERY_RASTER_HASH')
            with np.load(path,allow_pickle=False) as archive:
                require(tuple(archive.files)==FIELDS and
                        all(np.array_equal(recovered[k],archive[k]) for k in FIELDS) and
                        canonical(diag)==canonical(row['recovery_evidence']),'SAMPLED_RECOVERY_RECONSTRUCTION_DIFFERS')
            for name,addition in ADD_ARM.items():
                mask=recovered['base'] if addition is None else recovered['base']|recovered[addition]
                armhash=mask_sha(mask) if mask.any() else None
                require(armhash==row['arms'][name]['candidate_mask_sha256'],'SAMPLED_RECOVERY_ARM_HASH')
            samples.append(dict(frame_uid=f['frame_uid'],method=tracking_method,asset=refp))
    require(next(raw_rows,None) is None and receipt['method_rows']==2*len(frames)==receipt[
                'independently_replayed_exact_M0_frozen_gate_and_mask_rows'],'INCOMPLETE_REPLAY_READBACK')
    return {'method_rows':receipt['method_rows'],'exposures':len(frames),'rows_sha256':receipt['rows_sha256'],
            'receipt_sha256':digest(here/'receipt.json'),'m0_exact_rows':receipt['method_rows'],
            'offline_wall_compute_elapsed_s':receipt['offline_wall_compute_elapsed_s'],'totals':dict(counter),
            'reconstructed_sample_assets':samples}


def main(root):
    from replay_contact_baseline import consumer
    _,_,_,runtime=consumer(root,json_obj(root/'audit/visual_source_recovery.json'))
    protocol=json_obj(root/PLAN)
    q2_config=json_obj(root/'configs/q2_region_support.json')
    psha=digest(root/PLAN)
    prefix=json_obj(root/'results/recovery_prefix_check.json')
    require(prefix['status']=='PASS' and prefix['compared_rows']==2014,'MISSING_RECOVERY_PREFIX_CHECK')
    result={group:statistics(root,group,protocol,psha,q2_config) for group in protocol['inputs'] if group!=PREFIX}
    dump(root/'results/recovery_runtime_audit.json',
         {'status':'PASS','scope':'observation-only independent gate chronology and sampled mask recreation',
          'supervision_loaded':False,'candidate_protocol_sha256':psha,'runtime':runtime,
          'prefix_proof_sha256':digest(root/'results/recovery_prefix_check.json'),
          'exact_m0_total_rows':sum(row['m0_exact_rows'] for row in result.values()),
          'total_method_rows':sum(row['method_rows'] for row in result.values()),
          'recreated_asset_samples':sum(len(row['reconstructed_sample_assets']) for row in result.values()),
          'by_branch':result})
    print('PASS runtime archive',len(result),sum(len(row['reconstructed_sample_assets']) for row in result.values()))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args()
    main(args.root.resolve(strict=True))
