"""Chronological observation-only recovery next to the unchanged cumulative tracker."""
import argparse
from collections import Counter
import hashlib
from io import BytesIO
from itertools import islice, zip_longest
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from prepare_causal_mask_prop import FRAMES, dump
from region_recovery import recover
from region_support_q2 import RegionSupportQ2
from regression_inputs import digest, json_obj
from replay_causal_mask_prop import ObservationBoundary, array, parent_path, sealed_bytes
from replay_contact_baseline import canonical, consumer, require


PARENT = 'SIM-VT-MASK-PROP-01_20261121T092955Z_b150a4'
FULL = 'CONTACT__nominal'
PREFIX = FULL+'_prefix1007'
PLAN = 'configs/region_recovery_protocol.json'
OUT = 'predictions/recovery'
METHODS = ('V1','V2')
IDENTITY = ('sequence','observation_branch','rollout_id','physical_source_group_id',
            'trajectory_family_id','initialization_group_id','parent_snapshot_id','object_instance_id')
OBSERVATIONS = ('frame_id','frame_uid','source_step','source_time_s','delivery_step','delivery_time_s',
                'rgb','depth','support','accepted_anchor','anchor_newly_delivered')
ADD_ARM = {'M0':None,'M1':'appearance','M2':'geometry','M3':'joint'}
FIELDS = ('base','appearance','geometry','joint','unknown','search')


class RecoveryBoundary(ObservationBoundary):
    """Disallow any truth output and all parent observations except admitted current ones."""

    def check(self, event, args):
        if event == 'open' and not isinstance(args[0], int):
            path = Path(args[0]).resolve()
            if self.root in path.parents and path.relative_to(self.root).parts[0] in ('supervision','results'):
                raise PermissionError('Recovery cannot read evaluation artifacts')
        super().check(event,args)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def inventory(path):
    return {name:code for code,name in (s.split('  ',1) for s in path.read_text().splitlines())}


def prepare(root):
    parent = root.parent/PARENT
    ledger = inventory(parent/'SHA256SUMS')
    predecessor = json_obj(root/'configs/causal_mask_prop_freeze.json')
    require(digest(root/'configs/causal_mask_prop_freeze.json')==ledger['configs/causal_mask_prop_freeze.json'],
            'Parent causal protocol differs')
    locked = {p for p in predecessor['source_files']}
    locked.update(('source/replay_contact_baseline.py','source/region_recovery.py','source/test_region_recovery.py',
                   'source/replay_region_recovery.py','audit/visual_source_recovery.json',
                   'source/regression_inputs.py','source/replay_legacy_mask_prop.py',
                   'configs/legacy_observation_contract.json'))
    hashes = {name:digest(root/name) for name in sorted(locked)}
    require(all(hashes[name]==value for name,value in predecessor['source_files'].items()),'Inherited baseline changed')
    sources = {}
    for group, ref in predecessor['inputs'].items():
        if '_prefix' in group:
            continue
        raster_list = f'predictions/causal/{group}/causal_rows.jsonl'
        recfile = f'predictions/causal/{group}/causal_replay_receipt.json'
        receipt = json_obj(parent/recfile)
        require(digest(parent/recfile)==ledger[recfile] and receipt['status']=='PASS' and
                receipt['supervision_loaded'] is False and receipt['exposures']==ref['exposures'] and
                digest(parent/raster_list)==ledger[raster_list]==receipt['rows_sha256'],'Unsealed parent base sequence '+group)
        require(digest(root/ref['path'])==ref['sha256']==ledger[ref['path']],'Observation roster differs '+group)
        sources[group] = dict(input=ref, baseline_path=PARENT+'/'+raster_list, baseline_sha=ledger[raster_list],
                              baseline_receipt_path=PARENT+'/'+recfile,baseline_receipt_sha=ledger[recfile],scope='versions')
    original = sources[FULL]
    cutoff = 1007
    prefix_roster = root/f'configs/candidate_inputs/{PREFIX}.json'
    data = json_obj(root/original['input']['path'])
    data['frames'] = data['frames'][:cutoff]
    require(data['frames'][-1]['frame_id']==1006,'Truncated archive frame bound mismatch')
    dump(prefix_roster,data)
    base_cut = root/f'raw_references/{PREFIX}_baseline_rows.jsonl'
    with (root.parent/original['baseline_path']).open('rb') as allrows, base_cut.open('xb') as saved:
        for line in islice(allrows,cutoff*2):
            saved.write(line)
    sources[PREFIX] = dict(input={'path':prefix_roster.relative_to(root).as_posix(),
                                  'sha256':digest(prefix_roster),'exposures':cutoff},
                          baseline_path=base_cut.relative_to(root).as_posix(),baseline_sha=digest(base_cut),
                          parent_baseline_sha=original['baseline_sha'],scope='local_independently_truncated')
    tcfg = json_obj(root/'source_snapshot/frozen_visual/tracking_frozen.json')
    q1 = json_obj(root/'source_snapshot/frozen_visual/quality_protocol.json')
    parameters = {'radius_px':q1['outside_annulus_px'],'seed_radius_px':q1['outside_annulus_px'],
                  'depth_min_m':tcfg['depth_metric_min_m'],'depth_max_m':tcfg['depth_metric_max_m'],
                  'axial_floor_m':tcfg['geometric_depth_tolerance_floor_m'],
                  'axial_fraction':tcfg['geometric_depth_tolerance_relative'],
                  'plane_pixel_footprint':tcfg['forward_backward_error_max_px'],
                  'normal_dot_min':0.8660254037844386}
    dump(root/PLAN,{'status':'FROZEN_BEFORE_RECOVERY_CANDIDATE_REPLAY_AND_SCORING',
                   'parameters':parameters,
                   'provenance':{'radius':'one frozen Q1 annulus / LK window; local diagnostic bound',
                       'seed':'original mask cardinal-interior pixel with a valid 3D depth-normal stencil',
                       'axial_depth':'frozen tracker depth limits and V2 axial guard scale',
                       'normal_dot':'predeclared 30 degree same-face engineering screen; no result fitting',
                       'plane_bound':'min(axial V2 scale, one projected pixel footprint from frozen FB threshold), symmetric tangent residual',
                       'stencil':'one-pixel cardinal finite differences with inherited axial jump rejection',
                       'appearance':'exact frozen Q2 Lab target pixel vote from last legally delivered original detector mask',
                       'unknown':'bounded search outside original mask minus the joint support; pixels beyond search are untested',
                       'arms':{'M0':'unchanged','M1':'appearance only','M2':'geometry only',
                               'M3':'intersection only','M4':'structural abstention; no candidate'},
                       'mask_updates':'post-tracker wrapper. Each arm has independent Q1/Q2 causal state. Additions never mutate base tracker state',
                       'genuine_anchor':'pass-through detector mask; no recovery on reseed or invalid/stale track',
                       'reference_updates':'only a legally accepted archived detector anchor; no recovery self-training or halo projection',
                       'timebase':'archived source/delivery; independently sampled offline process times',
                       'truth':'all archived raw assets pinned; no supervision or contact outcomes in replay',
                       'protocol_scope':'seen simulation archives, conservative same-face extension; geometry and appearance are conditional evidence, not calibrated safety'},
                   'source_files':hashes,'parent_baseline_version':PARENT,'parent_checksum_sha256':digest(parent/'SHA256SUMS'),
                   'inputs':sources,'iou_diagnostic_min':0.5,'fit_or_threshold_sweep':False})
    print('Frozen recovery roster with',len(sources)-1,'branches and contact prefix to frame 1006')


def mask_sha(mask):
    storage = BytesIO()
    np.save(storage, mask, allow_pickle=False)
    return sha(storage.getvalue())


def packed(masks):
    storage = BytesIO()
    np.savez_compressed(storage, **{key:masks[key] for key in FIELDS})
    return storage.getvalue()


def refreshed(raw, mask, valid, support, available):
    """Use original timing/validity and recompute only candidate-associated diagnostics."""
    record = {k:raw[k] for k in ('visual_valid','detector_valid','tracker_valid','is_new_observation','evidence_kind',
                               'evidence_frame_id','evidence_source_step','evidence_source_time_s',
                               'evidence_delivery_step','evidence_delivery_time_s','visual_observation_age',
                               'last_detector_frame_id','last_detector_delivery_step','last_detector_delivery_time_s')}
    diag = raw['diagnostics'].copy()
    if available:
        v,u = np.nonzero(mask)
        pixels, n_support, n_valid = len(v), int(np.count_nonzero(mask & support)), int(np.count_nonzero(mask & valid))
        diag.update(predicted_mask_pixels=pixels,predicted_support_pixels=n_support,predicted_valid_depth_pixels=n_valid,
                    predicted_depth_valid_fraction=n_valid/n_support if n_support else None,
                    predicted_depth_coverage_of_mask=n_valid/pixels)
        record['mask_bbox_xywh'] = [int(u.min()),int(v.min()),int(u.max())+1-int(u.min()),int(v.max())+1-int(v.min())]
        record['mask_center_uv'] = [float(u.mean()),float(v.mean())]
    else:
        record['mask_bbox_xywh'] = record['mask_center_uv'] = None
    record['diagnostics'] = diag
    return record


def quality_record(raw, mask, available, valid, frame, rgb, depth, support, q1, q2):
    item = refreshed(raw,mask,valid,support,available)
    published = mask if available else None
    decision, _ = q1.step(raw['method'],item,frame,rgb,depth,support,published)
    verdict = q2.evaluate(rgb,published)
    gate = decision['q1_state']
    state = verdict['status'] if gate == 'VALID' else ('UNKNOWN' if gate == 'UNCERTAIN' else gate)
    return {**item,**decision, 'q1_available':gate=='VALID' and available,
            'q1_is_new_observation':gate=='VALID' and available and raw['is_new_observation'],
            'q2_available':state=='VALID' and available,
            'q2_is_new_observation':state=='VALID' and available and raw['is_new_observation'],
            'q2_state':state,'q2_reason':verdict['reason'] if gate=='VALID' else decision['q1_reason'],
            'q2_features':verdict,'candidate_present':available,'predicted_area_px':int(np.count_nonzero(mask)),
            'candidate_mask_sha256':mask_sha(mask) if available else None}


def refusal():
    return {'q1_state':'REJECTED','q2_state':'REJECTED','q1_reason':'ALL_REJECT_REFERENCE',
            'q2_reason':'ALL_REJECT_REFERENCE','q1_available':False,'q2_available':False,
            'q1_is_new_observation':False,'q2_is_new_observation':False,'candidate_present':False,
            'predicted_area_px':0,'candidate_mask_sha256':None,'evidence_source_step':None,
            'evidence_delivery_step':None}


def verify_base(raw, row):
    keys = ('q0_state','q_age_state','q_age_reason','q1_state','q1_reason','q2_state','q2_reason','q2_features',
            'q1_is_new_observation','q2_is_new_observation','pending_reacquire','reacquire_stage',
            'last_detector_anchor_frame','last_detector_anchor_age_s','last_detector_anchor_delivery_step',
            'features','diagnostics','mask_center_uv','mask_bbox_xywh')
    for key in keys:
        require(canonical(raw[key])==canonical(row[key]),f'M0_FROZEN_STATE_MISMATCH:{key}:{raw["frame_id"]}:{raw["method"]}')
    require(row['candidate_mask_sha256']==(raw['candidate_mask'] or {}).get('sha256'),
            f'M0_FROZEN_MASK_MISMATCH:{raw["frame_id"]}:{raw["method"]}')


def fresh(f, raw):
    return (not f['anchor_newly_delivered'] and raw['visual_valid'] and raw['tracker_valid'] and
            raw['is_new_observation'] and raw['evidence_kind']=='tracker' and
            raw['evidence_frame_id']==f['frame_id'] and raw['evidence_source_step']==f['source_step'] and
            raw['evidence_delivery_step']==f['delivery_step'])


def replay(root, group):
    protocol = json_obj(root/PLAN)
    require(protocol['status']=='FROZEN_BEFORE_RECOVERY_CANDIDATE_REPLAY_AND_SCORING','Missing frozen recovery protocol')
    for path, expected in protocol['source_files'].items():
        require(digest(root/path)==expected,'FROZEN_RECOVERY_SOURCE_CHANGED:'+path)
    versions = root.parent
    sample = protocol['inputs'][group]
    roster = root/sample['input']['path']
    prefix = group == PREFIX
    baseline = (root if prefix else versions)/sample['baseline_path']
    require(digest(roster)==sample['input']['sha256'] and digest(baseline)==sample['baseline_sha'],
            'FROZEN_OBSERVATION_BYTES_CHANGED')
    info = json_obj(roster)
    meta = info['metadata']
    frames = info['frames']
    require(f"{meta['sequence']}__{meta['observation_branch']}"==(FULL if prefix else group),
            'Recovery branch identity')
    require(frames and frames[0]['frame_id']==0 and len(frames)==sample['input']['exposures'],
            'Recovery exposure roster')
    require(all(set(f)==set(FRAMES)|{'detection_scheduled'} for f in frames),'Unapproved input keys')
    receiver,cv2,np,runtime = consumer(root,json_obj(root/'audit/visual_source_recovery.json'))
    qcfg = json_obj(root/'configs/q2_region_support.json')
    appearance = RegionSupportQ2(qcfg)
    q1 = {arm:receiver.gate_type(receiver.gate_config) for arm in ADD_ARM}
    q2 = {arm:{method:RegionSupportQ2(qcfg) for method in METHODS} for arm in ADD_ARM}
    settings = protocol['parameters']
    freeze_sha = digest(root/PLAN)
    out = root/OUT/group
    out.mkdir(parents=True)
    count = Counter()
    boundary = RecoveryBoundary(root,versions)
    old_file = baseline.open('r',encoding='utf-8')
    sys.addaudithook(boundary.check)
    begin = time.monotonic_ns()
    last_source = last_delivery = None
    last_anchor = None
    with old_file, (out/'rows.jsonl').open('xb') as log, (out/'offline_processing_clock.jsonl').open('xb') as clocks:
        for f in frames:
            started = time.monotonic_ns()
            source, delivery = f['source_step'],f['delivery_step']
            require(source<=delivery and f['source_time_s']<=f['delivery_time_s'] and
                    (last_source is None or last_source<source) and (last_delivery is None or last_delivery<=delivery),
                    'Invalid recovery observation chronology')
            last_source,last_delivery = source,delivery
            orig = [json.loads(next(old_file)) for _ in METHODS]
            for method,row in zip(METHODS,orig):
                require(row['method']==method and all(row[k]==f[k] for k in OBSERVATIONS) and
                        all(row[k]==meta[k] for k in IDENTITY),'Baseline proposal and source frame differ')
            baserefs = [{'path':PARENT+'/'+r['candidate_mask']['path'],'sha256':r['candidate_mask']['sha256']}
                        if r['candidate_mask'] else None for r in orig]
            refs = (f['rgb'],f['depth'],f['support'],f['accepted_anchor'], *baserefs)
            boundary.current = frozenset(parent_path(versions,r) for r in refs if r)
            rgb = cv2.imdecode(np.frombuffer(sealed_bytes(versions,f['rgb']),dtype=np.uint8),cv2.IMREAD_COLOR)
            require(rgb is not None,'Archived RGB unavailable')
            depth = array(np,sealed_bytes(versions,f['depth']),np.float32)
            support = array(np,sealed_bytes(versions,f['support']),np.bool_)
            require(rgb.shape[:2]==depth.shape==support.shape,'RECOVERY_RASTER_SHAPE')
            valid = support & np.isfinite(depth) & (depth>=settings['depth_min_m']) & (depth<=settings['depth_max_m'])
            resets = f['anchor_newly_delivered']
            require(resets==bool(f['accepted_anchor']) and (not resets or f['detection_scheduled']),
                    'Only scheduled legally delivered detection anchors')
            if resets:
                anchor = array(np,sealed_bytes(versions,f['accepted_anchor']),np.bool_)
                require(anchor.shape==depth.shape and anchor.any(),'Anchor raster unavailable')
                last_anchor = dict(frame_id=f['frame_id'],frame_uid=f['frame_uid'],source_step=source,delivery_step=delivery,
                                   source_time_s=f['source_time_s'],delivery_time_s=f['delivery_time_s'],
                                   asset=f['accepted_anchor'])
                appearance.anchor(rgb,anchor)
                for arms in q2.values():
                    for gate in arms.values():
                        gate.anchor(rgb,anchor)
                count['legal_anchor_count']+=1
            gate_frame = {key:f[key] for key in ('frame_id','camera_intrinsics','camera_pose','source_step','delivery_step')}
            gate_frame['accepted_detector_anchor'] = resets
            stage_cache = {}
            for method,raw,bref in zip(METHODS,orig,baserefs):
                eligible = fresh(f,raw)
                present = bref is not None
                base = array(np,sealed_bytes(versions,bref),np.bool_) if bref is not None else None
                if present:
                    require(base.shape==depth.shape and base.any(),'Original candidate raster unavailable')
                candidate_sha = bref['sha256'] if present else None
                cache_key = (candidate_sha,eligible)
                if cache_key not in stage_cache:
                    stage_cache[cache_key] = recover(base,rgb,depth,support,f,appearance,settings,eligible)
                masks,evidence = stage_cache[cache_key]
                count['appearance_candidate_exposure_method_rows']+=bool(masks['appearance'].any())
                count['geometry_candidate_exposure_method_rows']+=bool(masks['geometry'].any())
                count['joint_candidate_exposure_method_rows']+=bool(masks['joint'].any())
                summary = {}
                for arm,layer in ADD_ARM.items():
                    mask = masks['base'] if layer is None else masks['base'] | masks[layer]
                    arm_record = quality_record(raw,mask,present,valid,gate_frame,rgb,depth,support,q1[arm],q2[arm][method])
                    summary[arm] = arm_record
                    count[method+':'+arm+':Q1:'+arm_record['q1_state']]+=1
                    count[method+':'+arm+':Q2:'+arm_record['q2_state']]+=1
                summary['M4'] = refusal()
                verify_base(raw,summary['M0'])
                count['exact_M0_rows']+=1
                payload = packed(masks)
                filename = Path('recovery_candidates')/group/method/f'{f["frame_id"]:06d}.npz'
                logical = Path('recovery_candidates')/(FULL if prefix else group)/method/filename.name
                if not prefix:
                    p = root/filename
                    p.parent.mkdir(exist_ok=True,parents=True)
                    with p.open('xb') as handle:
                        handle.write(payload)
                log.write(canonical({**{k:meta[k] for k in IDENTITY},**{k:f[k] for k in OBSERVATIONS},
                    'method':method, 'asset':{'path':logical.as_posix(),'sha256':sha(payload)},
                    'baseline_ref':bref, 'anchor_reference':last_anchor,'recovery_eligible':eligible,
                    'base_count':int(np.count_nonzero(masks['base'])),
                    'appearance_count':int(np.count_nonzero(masks['appearance'])),
                    'geometry_count':int(np.count_nonzero(masks['geometry'])),
                    'joint_count':int(np.count_nonzero(masks['joint'])),
                    'unknown_count':int(np.count_nonzero(masks['unknown'])),
                    'search_count':int(np.count_nonzero(masks['search'])),
                    'recovery_evidence':evidence,'camera_intrinsics':f['camera_intrinsics'],'camera_pose':f['camera_pose'],
                    'tracker':{k:raw[k] for k in ('visual_quality_status','visual_reject_reason','visual_valid','tracker_valid',
                                  'visual_observation_age','current_depth_valid','evidence_frame_id','evidence_source_step',
                                  'evidence_source_time_s','evidence_delivery_step','evidence_delivery_time_s','evidence_kind',
                                  'is_new_observation','last_detector_frame_id','diagnostics')},
                    'transform':raw['transform'],'arms':summary}))
            finished = time.monotonic_ns()
            clocks.write(canonical(dict(frame_id=f['frame_id'],frame_uid=f['frame_uid'],
                started_ns=started,finished_ns=finished,elapsed_ns=finished-started,
                clock_scope='new offline process; excludes replay delivery record')))
        require(not old_file.readline(),'Baseline contains more exposures than observation stream')
    end = time.monotonic_ns()
    boundary.current = frozenset()
    dump(out/'receipt.json',dict(status='PASS',rows_sha256=digest(out/'rows.jsonl'),supervision_loaded=False,
       exposures=len(frames),method_rows=2*len(frames),checksum_counts=dict(count),baseline_route=sample,
       independently_replayed_exact_M0_frozen_gate_and_mask_rows=count['exact_M0_rows'],
       input_scope=meta['input_scope'],terminal_time_s=frames[-1]['delivery_time_s'] if prefix else meta['terminal_time_s'],
       raster_scope='compressed unsigned Boolean arrays; prefix stores only logical full-run path and hash',
       candidate_protocol_sha256=freeze_sha,online_delivery_latency_verified=False,
       offline_processing_clock_sha256=digest(out/'offline_processing_clock.jsonl'),offline_wall_compute_elapsed_s=(end-begin)/1e9,
       current_only_parent_open_calls=boundary.opens,runtime=runtime,recovered_mask_feedback_to_tracker=False,
       new_physical_trials=0,new_mj_steps=0,new_renders=0,new_yolo_calls=0,new_planning_calls=0,new_training_calls=0,
       hardware_connections=0))
    print(group,len(frames),count['exact_M0_rows'],count['joint_candidate_exposure_method_rows'],(end-begin)/1e9)


def compare_prefix(root):
    part=root/OUT/PREFIX
    full=root/OUT/FULL
    part_info=json_obj(part/'receipt.json')
    full_info=json_obj(full/'receipt.json')
    for here,receipt,expected in ((part,part_info,1007),(full,full_info,1013)):
        require(receipt['status']=='PASS' and receipt['exposures']==expected and
                receipt['rows_sha256']==digest(here/'rows.jsonl') and receipt['supervision_loaded'] is False,
                'Candidate prefix evidence not sealed')
    require(part_info['candidate_protocol_sha256']==full_info['candidate_protocol_sha256'],'Protocol changed between processes')
    parts=part_info['method_rows']
    seen=0
    with (part/'rows.jsonl').open('rb') as p,(full/'rows.jsonl').open('rb') as f:
        for x,y in zip_longest(p,islice(f,parts)):
            require(x==y,'CANDIDATE_PREFIX_STATE_CHANGED:'+str(seen))
            seen+=1
    require(seen==parts==2014,'Wrong prefix row count')
    dump(root/'results/recovery_prefix_check.json',dict(status='PASS',compared_rows=seen,compared_exposures=1007,
        last_frame_id=1006,independent_process=True,isolated_physically_truncated_observation_and_base_stream=True,
        exact_mask_hash_and_gate_states=True,full_rows_sha256=full_info['rows_sha256'],prefix_rows_sha256=part_info['rows_sha256'],
        offline_clock_fields_excluded=True))
    print('PASS prefix',seen)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    modes=parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--prepare',action='store_true')
    modes.add_argument('--group')
    modes.add_argument('--verify-prefix',action='store_true')
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    if args.prepare:
        prepare(root)
    elif args.verify_prefix:
        compare_prefix(root)
    else:
        replay(root,args.group)
