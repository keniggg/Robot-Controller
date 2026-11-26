"""Observation-only MASK-PROP baseline and one causal context-veto intervention."""
import argparse
from collections import Counter
from itertools import islice, zip_longest
import json
from pathlib import Path
import sys
import time

from motion_context_veto import motion_tracker
from prepare_causal_mask_prop import FRAMES, dump
from prepare_motion_runtime import MOTION_FREEZE, NEW_HOOK, NOMINAL, PREFIX
from region_support_q2 import RegionSupportQ2
from regression_inputs import digest, json_obj
from replay_causal_mask_prop import (
    METHODS, RECEIPT, ROW_NAME, ObservationBoundary, array, load_hook, mask_ref, parent_path, sealed_bytes,
)
from replay_contact_baseline import canonical, consumer, require
from replay_legacy_mask_prop import GROUPS, HistoricalConsumer


MATCH = 'motion_matches.jsonl'
PARENT = 'SIM-VT-MASK-PROP-01_20261121T092955Z_b150a4'
BASE = 'predictions/motion_baseline'
CANDIDATE = 'predictions/causal'


def replay(root, versions, group, mode):
    lock_path = root/MOTION_FREEZE
    spec = json_obj(lock_path)
    require(spec['status']=='FROZEN_BEFORE_MOTION_BRANCH_EXECUTION_AND_SUPERVISION',
            'MOTION_PROTOCOL_NOT_FROZEN')
    for path,sha in spec['source_files'].items():
        require(digest(root/path)==sha,'FROZEN_MOTION_SOURCE_CHANGED:'+path)
    source_path = root/spec['inputs'][group]['path']
    require(digest(source_path)==spec['inputs'][group]['sha256'],'MOTION_REPLAY_INPUT_CHANGED')
    archive = json_obj(source_path)
    frames = archive['frames']
    metadata = archive['metadata']
    prefix = group == PREFIX
    require(f"{metadata['sequence']}__{metadata['observation_branch']}" ==
            (NOMINAL if prefix else group),'MOTION_WRONG_ARCHIVED_BRANCH_ID')
    require(frames and len(frames)==spec['inputs'][group]['exposures'] and frames[0]['frame_id']==0,
            'MOTION_ROSTER_COUNT_OR_START')
    require(all(set(f)==set(FRAMES)|{'detection_scheduled'} for f in frames),'MOTION_RASTER_INPUT_WHITELIST')
    worker, cv2, np, runtime = consumer(root,json_obj(root/'audit/visual_source_recovery.json'))
    cfg_path = root/'configs/q2_region_support.json'
    verify_frozen_q = json_obj(root/'configs/causal_mask_prop_freeze.json')['source_files']
    for path,sha in verify_frozen_q.items():
        require(digest(root/path)==sha,'FROZEN_PARENT_CODE_OR_CONFIG_CHANGED:'+path)
    cfg = json_obj(cfg_path)
    worker.tracker_type = motion_tracker(load_hook(root/NEW_HOOK),cfg,mode=='veto')
    worker.reset_sequence(0)
    if group in GROUPS:
        contract = json_obj(root/'configs/legacy_observation_contract.json')
        for path,r in contract['historic_frozen_dispatcher_sources'].items():
            require(digest(root/path)==r['sha256'],'LEGACY_DISPATCH_ORIGIN_CHANGED')
        worker = HistoricalConsumer(worker)
    q2_gates = {m:RegionSupportQ2(cfg) for m in METHODS}
    out_base = root/(CANDIDATE if mode=='veto' else BASE)
    out = out_base/group
    logical = out_base/(NOMINAL if prefix else group)
    out.mkdir(parents=True,exist_ok=False)
    freeze_sha256 = digest(lock_path)
    boundary = ObservationBoundary(root,versions)
    sys.addaudithook(boundary.check)
    time_started = time.monotonic_ns()
    counts = Counter()
    with (out/ROW_NAME).open('xb') as science, (out/'offline_processing_clock.jsonl').open('xb') as clocks, (out/MATCH).open('xb') as pool:
        for f in frames:
            refs = f['rgb'],f['depth'],f['support'],f['accepted_anchor']
            boundary.current = frozenset(parent_path(versions,r) for r in refs if r)
            rgb=cv2.imdecode(np.frombuffer(sealed_bytes(versions,f['rgb']),dtype=np.uint8),cv2.IMREAD_COLOR)
            require(rgb is not None,'MOTION_ARCHIVE_RGB_DECODE_FAILED')
            depth=array(np,sealed_bytes(versions,f['depth']),np.float32)
            support=array(np,sealed_bytes(versions,f['support']),np.bool_)
            accepted=f['anchor_newly_delivered']
            anchor=array(np,sealed_bytes(versions,f['accepted_anchor']),np.bool_) if accepted else None
            require(accepted==bool(f['accepted_anchor']) and (not accepted or f['detection_scheduled']),
                    'MOTION_ARCHIVE_ANCHOR_DELIVERY_MISMATCH')
            packet=dict(frame={k:f[k] for k in (
                        'frame_id','source_step','source_time_s','delivery_step','delivery_time_s',
                        'camera_intrinsics','camera_pose','detection_scheduled')},rgb_bgr=rgb,
                        depth_m=depth,depth_support=support,accepted_detector_mask=anchor)
            packet['frame'].update(regular_sample=True,prediction_valid=accepted,accepted_detector_anchor=accepted)
            start=time.monotonic_ns()
            results=worker.consume(packet)
            buffered=[]
            for method in METHODS:
                row,mask,proposal,_outside=results[method]
                gate=q2_gates[method]
                if anchor is not None:
                    gate.anchor(rgb,anchor)
                require(worker.tracker.appearance.model.anchor_status == gate.anchor_status,
                        'MOTION_Q2_ANCHOR_STATUS_DIVERGED')
                evidence=gate.evaluate(rgb,mask)
                q1=row['q1_state']
                q2=evidence['status'] if q1=='VALID' else ('UNKNOWN' if q1=='UNCERTAIN' else q1)
                require(q2 in {'VALID','UNKNOWN','REJECTED'} and
                         (q2!='VALID' or mask is not None),'MOTION_Q2_USABILITY_CONTRACT')
                buffered.append((method,row,mask,proposal,evidence,q2))
            finish=time.monotonic_ns()
            clocks.write(canonical({'frame_id':f['frame_id'],'frame_uid':f['frame_uid'],
                'processing_started_monotonic_ns':start,'processing_finished_monotonic_ns':finish,
                'processing_duration_ns':finish-start,'scope':'new offline worker process clock only'}))
            for method,row,mask,proposal,evidence,q2 in buffered:
                name=f"{f['frame_id']:06d}.npy"
                refp=Path('masks')/method/name
                propp=Path('rejected_proposals')/method/name
                result=mask_ref(np,mask,root,out/refp,logical/refp,not prefix)
                rejected=mask_ref(np,proposal,root,out/propp,logical/propp,not prefix)
                allow_q1=row['q1_state']=='VALID'
                allow_q2=q2=='VALID'
                motion=worker.tracker.match_events[method]
                science.write(canonical({
                    **{k:metadata[k] for k in ('sequence','observation_branch','rollout_id','physical_source_group_id',
                        'trajectory_family_id','initialization_group_id','parent_snapshot_id','object_instance_id')},
                    **{k:f[k] for k in ('frame_uid','rgb','depth','support','accepted_anchor','anchor_newly_delivered')},
                    **row,'candidate_mask':result,'reject_proposal':rejected,
                    'q1_visual':result if allow_q1 else None,
                    'q1_is_new_observation':bool(allow_q1 and row['is_new_observation']),
                    'q2_state':q2,'q2_reason':evidence['reason'] if allow_q1 else row['q1_reason'],
                    'q2_features':evidence,'q2_visual':result if allow_q2 else None,
                    'q2_is_new_observation':bool(allow_q2 and row['is_new_observation']),
                    'transform':motion['transform'],
                }))
                pool.write(canonical({
                    **{k:metadata[k] for k in ('sequence','observation_branch')},'method':method,
                    **{k:f[k] for k in ('frame_uid','frame_id','source_step','source_time_s','delivery_step','delivery_time_s')},
                    'candidate_mask_source_sha256':result['sha256'] if result else None,
                    **motion,
                }))
                for quantity in ('pool_count','retained_count'):
                    counts[f'{method}_{quantity}']+=motion['fit'][quantity]
                counts[f"{method}_fit_invoked"]+=int(motion['fit']['fit_invoked'])
                counts[f"{method}_fit_installed"]+=int(motion['tracking_update_accepted'])
                counts[f"{method}_candidate"]+=int(mask is not None)
                counts[f"{method}_q1_{row['q1_state']}"]+=1
                counts[f"{method}_q2_{q2}"]+=1
            counts['accepted_anchors']+=int(accepted)
            counts['exposures']+=1
    end=time.monotonic_ns()
    dump(out/RECEIPT,{'status':'PASS','mode':mode,'input_manifest':spec['inputs'][group],
        'input_scope':metadata['input_scope'],'terminal_time_s':frames[-1]['delivery_time_s'] if prefix else metadata['terminal_time_s'],
        'rows_sha256':digest(out/ROW_NAME),'motion_matches_sha256':digest(out/MATCH),
        'offline_clock_sha256':digest(out/'offline_processing_clock.jsonl'),'offline_clock_elapsed_s':(end-time_started)/1e9,
        'processing_started_monotonic_ns':time_started,'processing_finished_monotonic_ns':end,
        'freeze_sha256':freeze_sha256,'exposures':counts['exposures'],'method_rows':counts['exposures']*2,
        'counts':dict(counts),'current_only_parent_observation_open_calls':boundary.opens,
        'prefix_rasters_hashed_not_redundantly_saved':prefix,'runtime':runtime,
        'supervision_loaded':False,'new_yolo_calls':0,'new_renders':0,'new_mj_steps':0,'hardware_connections':0})
    print(group,mode,counts,(end-time_started)/1e9)


def verify_prefix(root):
    full,prefix=(root/CANDIDATE/group for group in (NOMINAL,PREFIX))
    a,b=(json_obj(p/RECEIPT) for p in (full,prefix))
    require(a['exposures']==1013 and b['exposures']==1007 and a['freeze_sha256']==b['freeze_sha256'],
            'MOTION_PREFIX_ROSTER_OR_CONFIG')
    compared={}
    for name,field in ((ROW_NAME,'rows_sha256'),(MATCH,'motion_matches_sha256')):
        require(digest(full/name)==a[field] and digest(prefix/name)==b[field],'MOTION_PREFIX_SHA')
        with (full/name).open('rb') as f,(prefix/name).open('rb') as p:
            count=0
            for x,y in zip_longest(islice(f,b['method_rows']),p):
                require(x==y,f'MOTION_PREFIX_CHANGED:{name}:{count}')
                count+=1
        require(count==2014,'MOTION_PREFIX_COMPARISON_COUNT')
        compared[name]={'compared_rows':count,'full_sha256':a[field],'prefix_sha256':b[field]}
    dump(root/'results/causal_candidate_prefix_check.json',{'status':'PASS','compared_rows':2014,
         'compared_exposures':1007,'last_frame_id':1006,'separate_process':True,
         'new_process_clock_excluded_from_logic_comparison':True,'compared':compared})


def verify_baseline(root):
    baseline=root/BASE/NOMINAL
    old=root.parent/PARENT/CANDIDATE/NOMINAL
    parent_receipt=json_obj(old/RECEIPT)
    receipt=json_obj(baseline/RECEIPT)
    require(receipt['exposures']==parent_receipt['exposures']==1013,'MOTION_BASELINE_ROSTER')
    require(digest(old/ROW_NAME)==parent_receipt['rows_sha256'] and digest(baseline/ROW_NAME)==receipt['rows_sha256'],
            'MOTION_BASELINE_SEAL')
    require(receipt['runtime']==parent_receipt['runtime'],'MOTION_BASELINE_ENVIRONMENT_CHANGED')
    compared=Counter()
    with (baseline/ROW_NAME).open('rb') as f,(old/ROW_NAME).open('rb') as p:
        for x,y in zip_longest(f,p):
            require(x is not None and y is not None,'MOTION_BASELINE_ROWS_MISSING')
            new,original=json.loads(x),json.loads(y)
            for k in ('candidate_mask','reject_proposal','q1_visual','q2_visual'):
                if new.get(k) is not None:
                    ref=new[k]
                    path=ref['path']
                    if k in ('candidate_mask','reject_proposal'):
                        require(digest(root/path)==ref['sha256'] and
                                digest(root.parent/PARENT/original[k]['path'])==original[k]['sha256'],
                                'MOTION_BASELINE_MASK_RASTER_HASH')
                        compared['actual_rasters_read_back']+=1
                    ref['path']=path.replace(BASE,CANDIDATE,1)
            require(canonical(new)==y,'MOTION_BASELINE_ROW_CHANGED:'+str((new['frame_id'],new['method'])))
            for key in ('diagnostics','q2_features','transform'):
                require(canonical(new[key])==canonical(original[key]),'MOTION_BASELINE_FLOAT_CHANGED')
                compared['floats_and_derived_fields']+=1
            for key in ('source_step','source_time_s','delivery_step','delivery_time_s','frame_uid'):
                require(canonical(new[key])==canonical(original[key]),'MOTION_BASELINE_SEALED_TIME_CHANGED')
                compared['original_timing_fields']+=1
            for key in ('q1_state','q2_state','tracker_valid','visual_quality_status'):
                require(new[key]==original[key],'MOTION_BASELINE_DISCRETE_STATE_CHANGED')
                compared['discrete_decisions']+=1
            compared['canonical_rows_after_path_rebase']+=1
    require(compared['canonical_rows_after_path_rebase']==2014+12,'MOTION_BASELINE_VALIDATION_COUNT')
    dump(root/'results/motion_baseline_exact.json',{'status':'PASS','exposures':1013,
        'method_rows':2026,'compared':dict(compared),'original_version':PARENT,
        'old_runtime':parent_receipt['runtime'],'baseline_rows_sha256':receipt['rows_sha256'],
        'parent_rows_sha256':parent_receipt['rows_sha256'],'mask_and_outputs_compared_exactly':True,
        'baseline_archived_relative_mask_path_is_intentionally_different':True,
        'offline_clock_excluded_not_a_recreated_online_timestamp':True})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    task=p.add_mutually_exclusive_group(required=True)
    task.add_argument('--group')
    task.add_argument('--verify-prefix',action='store_true')
    task.add_argument('--verify-baseline',action='store_true')
    p.add_argument('--mode',choices=('baseline','veto'),default='veto')
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    if args.verify_prefix:
        verify_prefix(root)
    elif args.verify_baseline:
        verify_baseline(root)
    else:
        require(args.mode=='veto' or args.group==NOMINAL,'BASELINE_SCOPE_RESTRICTED_TO_CONTACT')
        replay(root,root.parent,args.group,args.mode)
