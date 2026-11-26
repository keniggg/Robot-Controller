"""Run a causal cumulative-mask branch on approved archived observations only."""
import argparse
from collections import Counter
from io import BytesIO
from itertools import islice, zip_longest
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

from mask_propagation import causal_tracker
from prepare_causal_mask_prop import FRAMES, HOOK, PREFIX, dump
from regression_inputs import digest, json_obj
from replay_contact_baseline import canonical, consumer, require


METHODS = ("V1", "V2")
FREEZE = "configs/causal_mask_prop_freeze.json"
ROW_NAME = "causal_rows.jsonl"
RECEIPT = "causal_replay_receipt.json"
REPLAY_DIR = "predictions/causal"


class ObservationBoundary:
    """Prevent the candidate Python process from opening archive supervision or other frames."""
    def __init__(self, root, versions):
        self.root = root
        self.versions = versions
        self.current = frozenset()
        self.opens = 0

    def check(self, event, args):
        if event != "open" or isinstance(args[0], int):
            return
        path, _mode, flags = args
        path = Path(path).resolve()
        if self.versions in path.parents and self.root not in path.parents:
            if path not in self.current:
                raise PermissionError(f"Input is not a current approved observation: {path}")
            self.opens += 1
        if (flags & 3 or flags & 64) and self.root not in path.parents:
            raise PermissionError(f"Output is outside the new research version: {path}")


def load_hook(path):
    alias = "mask_prop_reference_tracker_hook"
    spec = importlib.util.spec_from_file_location(alias, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[alias] = module
    spec.loader.exec_module(module)
    return module


def parent_path(versions, ref):
    relative = Path(ref["path"])
    candidate = versions/relative
    require(not relative.is_absolute() and ".." not in relative.parts
            and candidate.resolve(strict=True)==candidate,
            "NONCANONICAL_PARENT_OBSERVATION")
    return candidate


def sealed_bytes(versions, ref):
    data = parent_path(versions,ref).read_bytes()
    require(hashlib.sha256(data).hexdigest()==ref["sha256"],
            "INPUT_ASSET_HASH_MISMATCH:" + ref["path"])
    return data


def array(np, data, dtype):
    value = np.load(BytesIO(data), allow_pickle=False)
    require(value.ndim == 2 and value.dtype == dtype, "ARCHIVED_INPUT_RASTER_FORMAT")
    return value


def mask_ref(np, mask, root, physical, logical, write):
    if mask is None:
        return None
    require(mask.ndim==2 and mask.dtype==np.bool_ and mask.any(), "OUTPUT_MASK_FORMAT")
    buf = BytesIO()
    np.save(buf, mask, allow_pickle=False)
    payload = buf.getvalue()
    if write:
        physical.parent.mkdir(exist_ok=True, parents=True)
        with physical.open('xb') as stream:
            stream.write(payload)
    return {'path':logical.relative_to(root).as_posix(),
            'sha256':hashlib.sha256(payload).hexdigest(), 'area_px':int(mask.sum())}


def replay(root, versions, group):
    frozen = json_obj(root/FREEZE)
    require(frozen['status']=="FROZEN_BEFORE_CAUSAL_REPLAY_AND_SUPERVISION",
            "REPLAY_WAS_NOT_FROZEN")
    for path, sha in frozen['source_files'].items():
        require(digest(root/path)==sha, "PRE_REGISTERED_SOURCE_CHANGED:"+path)
    input_ref = frozen['inputs'][group]
    input_path = root/input_ref['path']
    require(digest(input_path)==input_ref['sha256'], "CAUSAL_INPUT_MANIFEST_CHANGED")
    archive = json_obj(input_path)
    frames = archive['frames']
    metadata = archive['metadata']
    is_prefix = group == PREFIX
    require(f"{metadata['sequence']}__{metadata['observation_branch']}" ==
            ('CONTACT__nominal' if is_prefix else group),
            "WRONG_ARCHIVED_BRANCH_ID")
    require(len(frames)==input_ref['exposures'] and frames
            and frames[0]['frame_id']==0, "EMPTY_OR_UNEXPECTED_ARCHIVE_ROSTER")
    require(all(set(item)==set(FRAMES)|{'detection_scheduled'} for item in frames),
            "UNAPPROVED_FRAME_FIELDS")

    worker, cv2, np, runtime = consumer(root, json_obj(root/'audit/visual_source_recovery.json'))
    worker.tracker_type = causal_tracker(load_hook(root/HOOK))
    worker.reset_sequence(0)
    # Import and verify frozen Q2 before the strict per-observation file guard.
    from region_support_q2 import RegionSupportQ2
    q2_config = json_obj(root/'configs/q2_region_support.json')
    gates = {method:RegionSupportQ2(q2_config) for method in METHODS}

    out = root/REPLAY_DIR/group
    logical = root/REPLAY_DIR/("CONTACT__nominal" if is_prefix else group)
    out.mkdir(parents=True, exist_ok=False)
    boundary = ObservationBoundary(root, versions)
    sys.addaudithook(boundary.check)
    counter=Counter()
    begin=time.monotonic_ns()
    with (out/ROW_NAME).open('xb') as rows, (out/'offline_processing_clock.jsonl').open('xb') as clocks:
        for f in frames:
            refs = (f['rgb'], f['depth'], f['support'], f['accepted_anchor'])
            boundary.current = frozenset(parent_path(versions,r) for r in refs if r)
            rgb = cv2.imdecode(np.frombuffer(sealed_bytes(versions,f['rgb']),dtype=np.uint8),cv2.IMREAD_COLOR)
            require(rgb is not None, "ARCHIVED_RGB_DECODE_FAILED")
            depth = array(np, sealed_bytes(versions,f['depth']), np.float32)
            support = array(np, sealed_bytes(versions,f['support']), np.bool_)
            accepted = f['anchor_newly_delivered']
            anchor = array(np, sealed_bytes(versions,f['accepted_anchor']), np.bool_) if accepted else None
            require(accepted==bool(f['accepted_anchor']) and
                    (not accepted or f['detection_scheduled']), "ARCHIVED_ANCHOR_DELIVERY_MISMATCH")
            packet = dict(frame={key:f[key] for key in (
                'frame_id','source_step','source_time_s','delivery_step','delivery_time_s',
                'camera_intrinsics','camera_pose','detection_scheduled')}, rgb_bgr=rgb,
                depth_m=depth,depth_support=support,accepted_detector_mask=anchor)
            packet['frame'].update(regular_sample=True, prediction_valid=accepted,
                                   accepted_detector_anchor=accepted)
            start = time.monotonic_ns()
            outputs = worker.consume(packet)
            output_rows=[]
            for method in METHODS:
                record, mask, proposal, _outside = outputs[method]
                q2= gates[method]
                if anchor is not None:
                    q2.anchor(rgb,anchor)
                feature=q2.evaluate(rgb,mask)
                q1=record['q1_state']
                q2_state=feature['status'] if q1=='VALID' else ('UNKNOWN' if q1=='UNCERTAIN' else q1)
                require(q2_state in {'VALID','UNKNOWN','REJECTED'} and
                        (q2_state!='VALID' or mask is not None),"Q2_USABILITY_CONTRACT")
                output_rows.append((method,record,mask,proposal,feature,q2_state))
            finish = time.monotonic_ns()
            clocks.write(canonical({'frame_id':f['frame_id'],'frame_uid':f['frame_uid'],
                'processing_started_monotonic_ns':start,'processing_finished_monotonic_ns':finish,
                'processing_duration_ns':finish-start,'scope':'new offline worker process clock only'}))
            for method,record,mask,proposal,feature,q2_state in output_rows:
                name = f"{f['frame_id']:06d}.npy"
                refp = Path('masks')/method/name
                propp = Path('rejected_proposals')/method/name
                allow_q1=record['q1_state']=='VALID'
                allow_q2=q2_state=='VALID'
                mask_asset=mask_ref(np,mask,root,out/refp,logical/refp,not is_prefix)
                proposal_asset=mask_ref(np,proposal,root,out/propp,logical/propp,not is_prefix)
                rows.write(canonical({
                    **{key:metadata[key] for key in (
                       'sequence','observation_branch','rollout_id','physical_source_group_id',
                       'trajectory_family_id','initialization_group_id','parent_snapshot_id','object_instance_id')},
                    **{key:f[key] for key in ('frame_uid','rgb','depth','support','accepted_anchor','anchor_newly_delivered')},
                    **record, 'candidate_mask':mask_asset, 'reject_proposal':proposal_asset,
                    'q1_visual':mask_asset if allow_q1 else None,
                    'q1_is_new_observation':bool(allow_q1 and record['is_new_observation']),
                    'q2_state':q2_state,'q2_reason':feature['reason'] if record['q1_state']=='VALID' else record['q1_reason'],
                    'q2_features':feature,'q2_visual':mask_asset if allow_q2 else None,
                    'q2_is_new_observation':bool(allow_q2 and record['is_new_observation']),
                    'transform':worker.tracker.transform_events[method],
                }))
                counter[f"{method}_candidate"]+=int(mask is not None)
                counter[f"{method}_q1_{record['q1_state']}"]+=1
                counter[f"{method}_q2_{q2_state}"]+=1
            counter['accepted_anchors']+=int(accepted)
            counter['exposures']+=1
    elapsed=(time.monotonic_ns()-begin)/1e9
    dump(out/RECEIPT,{
        'status':'PASS','input_manifest':input_ref,'input_scope':metadata['input_scope'],
        'terminal_time_s':metadata['terminal_time_s'] if not is_prefix else frames[-1]['delivery_time_s'],
        'science_scope':'causal replay with fresh tracker and frozen quality states in each branch',
        'rows_sha256':digest(out/ROW_NAME),'offline_clock_sha256':digest(out/'offline_processing_clock.jsonl'),
        'offline_clock_elapsed_s':elapsed,'causal_freeze_sha256':digest(root/FREEZE),
        'exposures':counter['exposures'],'method_rows':counter['exposures']*len(METHODS),
        'prefix_rasters_hashed_not_redundantly_saved':is_prefix,'runtime':runtime,
        'counts':dict(counter),'current_only_parent_observation_open_calls':boundary.opens,
        'supervision_loaded':False, 'new_yolo_calls':0,'new_renders':0,'new_mj_steps':0,'hardware_connections':0,
    })
    print(group,counter,elapsed)


def verify_prefix(root):
    full=root/REPLAY_DIR/'CONTACT__nominal'
    prefix=root/REPLAY_DIR/PREFIX
    a,b=(json_obj(p/RECEIPT) for p in (full,prefix))
    require(a['status']==b['status']=='PASS' and a['exposures']==1013 and b['exposures']==805
            and a['causal_freeze_sha256']==b['causal_freeze_sha256'],
            "MISSING_EXACT_FULL_AND_PREFIX_RUNS")
    h = hashlib.sha256()
    with (full/ROW_NAME).open('rb') as x, (prefix/ROW_NAME).open('rb') as y:
        count=0
        for one,two in zip_longest(islice(x,b['method_rows']),y):
            require(one==two,f"FUTURE_CHANGED_PREFIX_OUTPUT_ROW:{count}")
            h.update(two)
            count+=1
    require(digest(full/ROW_NAME)==a['rows_sha256'] and
            h.hexdigest()==b['rows_sha256'] and count==1610,"PREFIX_ROW_DIGEST_MISMATCH")
    dump(root/'results/causal_candidate_prefix_check.json',{
        'status':'PASS','compared_rows':count,'compared_exposures':805,
        'compared_scope':'separate candidate process, truncated observation roster; canonical row bytes, raster hashes, Q1/Q2 decisions, transforms and anchors',
        'new_process_clock_excluded_from_logic_comparison':True,
        'prefix_rows_sha256':b['rows_sha256'],'full_rows_sha256':a['rows_sha256'],
        'full_roster_hash':a['input_manifest']['sha256'],'prefix_roster_hash':b['input_manifest']['sha256'],
    })


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--versions',type=Path)
    scope=parser.add_mutually_exclusive_group(required=True)
    scope.add_argument('--group')
    scope.add_argument('--verify-prefix',action='store_true')
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    if args.verify_prefix:
        verify_prefix(root)
    else:
        replay(root,(args.versions or root.parent).resolve(strict=True),args.group)
